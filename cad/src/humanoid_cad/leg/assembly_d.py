"""Leg D below the knee on the 2-joint rig: how it goes together (the builder 2026-11-30: "assembly instructions and
diagram like before"). Pictures only; the steps are in assembly/LEGD_ASSEMBLY.md.

  L2_leg_D_assembly.png          two cuts seen from the front, every screw with the way it goes in: through the
                                 shin's middle (knee, lower ankle motor, ankle) and through the rods' line (both
                                 crank pins, both rods, both yokes)
  L2_leg_D_assembly_sides.png    the shin, ankle and foot from the motor side and from the bearing side, labelled
  L2_leg_D_assembly_details.png  close-ups: the foot's middle (knuckle, roll axle), a crank's fork, a yoke from above

Frame F (the knee's frame): x forward (toe), y up the leg (knee axis 0, ankle -205), z along the knee axis:
small z = outboard = the motor side (where M02 and M03 sit), large z = inboard = the bearing side.
"""

from __future__ import annotations

import math

import cadquery as cq
import numpy as np

from humanoid_cad.features import disc
from humanoid_cad.leg import ankle as A
from humanoid_cad.leg import calf as C
from humanoid_cad.leg import shin_pr as SP
from humanoid_cad.leg import thigh as TH
from humanoid_cad.leg.link import Link

LINK_D = Link("thigh", "T", TH.THIGH, TH.HIP_RIG, SP.KNEE_D, top_label="hip", bottom_label="knee", leads=True)
GREY, HW, SCREW = "#8a8a8a", "#9a9a9a", "black"
STYLE = {  # scene name -> (label, colour)
  "T3": ("T3", "#6a51a3"), "T4D": ("T4D", "saddlebrown"), "M03": ("M03", GREY),
  "shin outer": ("D1", "darkorange"), "shin mount": ("D2", "olive"), "shin inner": ("D3", "tab:green"),
  "shin ankle cheek": ("D4", "teal"), "knuckle": ("D5", "tab:purple"),
  "foot cheek (front)": ("D6", "mediumvioletred"), "foot cheek (back)": ("D7", "mediumvioletred"),
  "sole": ("D8", "tab:blue"), "pad": ("D9", "#333333"),
  "heel post (outboard)": ("D10", "darkcyan"), "heel post (inboard)": ("D10", "darkcyan"),
  "yoke (outboard)": ("D11", "deeppink"), "yoke (inboard)": ("D11", "deeppink"),
  "crank HI": ("D15", "tab:red"), "crank LO": ("D16", "tab:red"),
  "rod (outboard)": ("D17", "goldenrod"), "rod (inboard)": ("D18", "goldenrod"),
  "HI motor": ("M04", GREY), "LO motor": ("M05", GREY),
}
FS = 9.5  # annotation font size


def _colour(name: str) -> str:
  if name in STYLE:
    return STYLE[name][1]
  if name.startswith("hw "):
    return SCREW
  if "rod end" in name:
    return "goldenrod"
  if "xt30" in name:
    return "#444444"
  return HW  # bearings, axles, knee hardware


def _z_cyl(d: float, z0: float, z1: float, x: float = 0.0, y: float = 0.0) -> cq.Shape:
  return disc(d, min(z0, z1), max(z0, z1), x, y)


def _hex_z(af: float, z0: float, z1: float, x: float, y: float) -> cq.Shape:
  z0, z1 = min(z0, z1), max(z0, z1)
  return cq.Workplane("XY").workplane(offset=z0).center(x, y).polygon(6, af / math.cos(math.pi / 6)).extrude(z1 - z0).val()


def _screw_z(x, y, z_face, s, length, washers=1, head=(8.5, 5.0), nut_z=None) -> cq.Shape:
  """An M5 screw along z: head outside z_face on the side -s, `washers` 1 mm washers under it, shank `length` from
  under the head toward +s; a nut whose far face is at nut_z."""
  zw = z_face - s * washers
  parts = [_z_cyl(10.0, z_face, zw, x, y)] if washers else []
  parts += [_z_cyl(head[0], zw, zw - s * head[1], x, y), _z_cyl(5.0, zw, zw + s * length, x, y)]
  if nut_z is not None:
    parts.append(_hex_z(8.0, nut_z, nut_z - s * 4.0, x, y))
  out = parts[0]
  for p in parts[1:]:
    out = out.fuse(p)
  return out


def hardware() -> dict[str, cq.Shape]:
  """The M5 pins and pivots of the rods (for the close-ups): crank pins, yoke pins, yoke pivots, at neutral."""
  out = {}
  cr = C.crank_angle(0.0, 0.0)
  for m, side, c in ((C.HI, "outboard", cr[0]), (C.LO, "inboard", cr[1])):
    x = m["arm"] * C.R_C  # in the motor's frame: the pin along +z, down through cheek 2, the ball, into the nut
    pin = _screw_z(x, 0.0, C.CHEEK2[1], -1, 25.0, washers=2, nut_z=C.NUT_Z[0])
    out[f"hw crank pin ({side})"] = C.place(pin, m, c)
  for s, side in ((-1, "outboard"), (+1, "inboard")):
    zp = C.HI["foot_z"] if s < 0 else C.LO["foot_z"]
    z_head = zp + s * (A.BALL_W / 2 + A.WASHER + A.YK_HEAD_T)  # the head cheek's outer face
    z_nut = zp - s * (A.BALL_W / 2 + A.WASHER + A.YK_NUT_T)  # the nut cheek's face toward the middle
    pin = _screw_z(A.RX, A.AY, z_head, -s, 25.0, washers=0, nut_z=z_nut + s * 4.5)
    for zw in (zp - A.BALL_W / 2, zp + A.BALL_W / 2):  # a washer each side of the ball
      pin = pin.fuse(_z_cyl(10.0, zw, zw + (1.0 if zw > zp else -1.0), A.RX, A.AY))
    out[f"hw yoke pin ({side})"] = pin
    for sg in (1, -1):  # pivots along x: head + washer outside each prong, into the nut trapped in the yoke's bar
      xf = A.RX + sg * A.PV_X[1]
      piv = A.cyl(10.0, (xf, A.AY, zp), (xf + sg * 1.0, A.AY, zp)).fuse(
        A.cyl(8.5, (xf + sg * 1.0, A.AY, zp), (xf + sg * 6.0, A.AY, zp))).fuse(
        A.cyl(5.0, (xf + sg * 1.0, A.AY, zp), (xf + sg * 1.0 - sg * A.PIVOT_L, A.AY, zp)))
      out[f"hw pivot ({side}, {'front' if sg > 0 else 'back'})"] = piv
  return out


def scene() -> dict[str, cq.Shape]:
  """Everything below the thigh's lap at neutral (foot level, knee straight), in F."""
  out = {"T3": LINK_D.from_bottom(LINK_D.piece3()), "T4D": LINK_D.from_bottom(LINK_D.piece4()), "M03": TH.KNEE.motor()}
  out.update({k: LINK_D.from_bottom(v) for k, v in LINK_D.bottom_hardware().items()})
  out["knee 608 (D3)"] = A._b608((0.0, 0.0, 39.5), (0.0, 0.0, 46.5))
  out.update({k: s for k, (s, _) in A.scene(0.0, 0.0).items()})
  for m, side in ((C.HI, "outboard"), (C.LO, "inboard")):
    top, _ = C.rod_line(m, C.crank_angle(0.0, 0.0)[0])
    out[f"rod end at the crank ({side})"] = A.head(np.array([top.x, top.y, top.z]), np.array([0.0, 0.0, 1.0]))
  out.update(hardware())
  return out


_MESH: dict[str, object] = {}


def _mesh(name: str, shape: cq.Shape):
  from humanoid_cad import preview

  if name not in _MESH:
    _MESH[name] = preview.mesh(shape, 0.15)
  return _MESH[name]


def _cut(ax, parts: dict[str, cq.Shape], normal, origin, cols, skip=(), flip=(1.0, 1.0)) -> None:
  """Outline every part where the plane cuts it, plotted as (coordinate cols[0], cols[1]) times flip."""
  import trimesh
  from matplotlib.collections import LineCollection

  for n, s in parts.items():
    if any(k in n for k in skip):
      continue
    segs = trimesh.intersections.mesh_plane(_mesh(n, s), plane_normal=normal, plane_origin=origin)
    if len(segs):
      xy = segs[:, :, list(cols)] * np.array(flip)
      ax.add_collection(LineCollection(xy, colors=_colour(n), linewidths=1.3 if n in STYLE else 1.0))


def _tag(ax, x, y, text, colour, fs=10.5) -> None:
  ax.text(x, y, text, color=colour, fontsize=fs, fontweight="bold", ha="center", va="center",
          bbox=dict(fc="white", ec=colour, lw=0.8, alpha=0.92), zorder=20)


def _arrow(ax, p0, p1, colour="green", lw=2.2) -> None:
  ax.annotate("", xy=p1, xytext=p0, arrowprops=dict(arrowstyle="-|>", lw=lw, color=colour, mutation_scale=16), zorder=15)


def _note(ax, x, y, text, side, colour="green") -> None:
  """Margin text: side -1 = the motor side (right of the leg, text runs right), +1 = the bearing side (left)."""
  ax.text(x, y, text, fontsize=FS, color=colour, ha="left" if side < 0 else "right", va="center", zorder=16,
          bbox=dict(fc="white", ec="none", alpha=0.75, pad=0.5))


def _front_axes(ax, title: str) -> None:
  ax.set_aspect("equal")
  ax.set_xlim(235, -205)
  ax.set_ylim(A.SOLE_BOT - 45, 168)
  ax.grid(alpha=0.2)
  ax.set_xlabel("<- bearing side (toward the middle of the robot)              motor side (M02, M03) ->", fontsize=10)
  ax.set_title(title, fontsize=12)


# --- picture 1: the two front cuts --------------------------------------------------------------------------
def render_cuts(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  parts = scene()
  ay, rx = A.AY, A.RX
  L, R = 100, -40  # margin text anchors (z): bearing side (text runs left from here), motor side (runs right)
  fig, (a1, a2) = plt.subplots(1, 2, figsize=(22, 13.5))
  fig.suptitle("Leg D below the knee on the 2-joint rig (left leg), seen from the front: green arrows = every screw and the "
               "way it goes in.  M04 = calf (upper) ankle motor, M05 = lower ankle motor.  Foot level, knee straight.",
               fontsize=13)

  # --- A: the shin's middle (x = 0): knee, D1 / D2 / D3, the lower motor, the crown, the ankle ----------------------
  ax = a1
  _cut(ax, parts, [1, 0, 0], [0, 0, 0], (2, 1), skip=("xt30", "hw "))
  for n, (z, y) in {"T3": (-5, 110), "T4D": (52, 110), "M03": (-22, 22), "shin outer": (12, -32), "shin mount": (4, -90),
                    "shin inner": (42, -40), "LO motor": (22, -140), "crank LO": (60, -105), "shin ankle cheek": (11, -168),
                    "knuckle": (27, -236), "sole": (-10, -262), "pad": (60, -279)}.items():
    _tag(ax, z, y, STYLE[n][0] + (" (lower)" if n == "LO motor" else ""), STYLE[n][1])
  lap_y = sorted(y + TH.THIGH for _, y in LINK_D.lap_bolts)
  for y in sorted(set(lap_y)):
    _arrow(ax, (-32, y), (8, y))
    _arrow(ax, (74, y), (38, y))
  _note(ax, R, lap_y[-1], "3x M4x16: T3 -> T1 (the lap: these stay)", -1)
  _note(ax, L, lap_y[-1], "3x M4x16: T4D -> T2 (the lap)", 1)
  col_y = LINK_D.col_bolts[0][1] + TH.THIGH
  _arrow(ax, (-32, col_y), (8, col_y))
  _note(ax, R, col_y, "2x M4x16: T3 -> T4D's column", -1)
  _arrow(ax, (72, 0), (58, 0))
  _note(ax, L, 12, "knee axle: the 8x16 shoulder bolt from T4D's side\nthrough T4D and D3's 608; M6 nylock in the middle", 1)
  _arrow(ax, (32, -12), (4, -12))
  _note(ax, L, -18, "6x M4x16 + washers: D1 onto M03's output\n(heads in the open middle: BEFORE D3 goes on)", 1)
  _arrow(ax, (-16, SP.COL_BOLTS[0][1]), (24, SP.COL_BOLTS[0][1]))
  _note(ax, R, SP.COL_BOLTS[0][1], "2x M4x16: D1 -> D3's column\n(from D1's motor-side face)", -1)
  _arrow(ax, (-16, SP.LAP_BOLTS[0][1]), (14, SP.LAP_BOLTS[0][1]))
  _note(ax, R, SP.LAP_BOLTS[0][1] - 3, "2x M4x16: D2 -> D1's lap\n(from D2's motor-side face)", -1)
  _arrow(ax, (62, C.LO["y"] + 30), (40, C.LO["y"] + 30))
  _note(ax, L, C.LO["y"] + 34, "5x M3x12 + washers: M05 into D3\n(from D3's bearing-side face)", 1)
  _arrow(ax, (78, C.LO["y"] - 12), (52, C.LO["y"] - 12))
  _note(ax, L, C.LO["y"] - 16, "6x M4x16 + washers: D16 crank\nonto M05's output", 1)
  for _, y in SP.CROWN_BOLTS:
    _arrow(ax, (-16, y), (24, y))
  _note(ax, R, SP.CROWN_BOLTS[1][1], "2x M4x16: D4 -> D3's crown", -1)
  _arrow(ax, (-12, ay), (47, ay))
  _note(ax, R, ay - 14, "pitch axle: 8x30 shoulder bolt (printed D12 for now)\nfrom D4's outside through D4, D5 and D3;\n"
        "M6 nut (D14) on D3's bearing side", -1)
  ax.plot([A.AZ], [A.RY], "o", ms=10, mfc="none", mec="green", mew=2.2, zorder=16)
  ax.annotate("", xy=(A.AZ + 2, A.RY), xytext=(L - 4, A.RY + 8), arrowprops=dict(arrowstyle="-", color="green", lw=1))
  _note(ax, L, A.RY + 8, "roll axle 8x40 (printed D13): runs front to back\nthrough D6, D5, D7 (see the details picture)", 1)
  for z in (A.AZ - 3.0, A.AZ + 4.0, -2.5, 54.5):
    _arrow(ax, (z, A.SOLE_BOT - 22), (z, A.SOLE_TOP + 4))
  _note(ax, L, A.SOLE_BOT - 30, "8x M4x10 from below: 4 into the foot cheeks D6/D7,\n4 into the two heel posts D10", 1)
  _front_axes(ax, "cut through the shin's middle (the knee and the ankle axles)")

  # --- B: the rods' line (x = -43.75): both crank pins, both rods, both yokes, both heel posts -----------------------
  ax = a2
  _cut(ax, parts, [1, 0, 0], [rx, 0, 0], (2, 1), skip=("xt30",))
  for n, (z, y) in {"shin mount": (-6, -38), "HI motor": (26, -56), "crank HI": (-24, -50), "shin inner": (40, -150),
                    "LO motor": (24, -112), "crank LO": (80, -128), "rod (outboard)": (-24, -150), "rod (inboard)": (78, -180),
                    "yoke (outboard)": (-36, ay + 3), "yoke (inboard)": (86, ay + 3), "heel post (outboard)": (-36, ay - 30),
                    "heel post (inboard)": (88, ay - 30), "sole": (26, -262)}.items():
    _tag(ax, z, y, STYLE[n][0] + {"HI motor": " (calf)", "LO motor": " (lower)"}.get(n, ""), STYLE[n][1])
  cr = C.crank_angle(0, 0)
  hi_pin, lo_pin = C.rod_line(C.HI, cr[0])[0], C.rod_line(C.LO, cr[1])[0]
  _arrow(ax, (-14, C.HI["y"] + 32), (6, C.HI["y"] + 32))
  _note(ax, R, C.HI["y"] + 40, "5x M3x12 + washers: M04 into D2\n(from D2's motor-side face)", -1)
  _arrow(ax, (-42, C.HI["y"] - 22), (-6, C.HI["y"] - 22))
  _note(ax, R, C.HI["y"] - 20, "6x M4x16 + washers: D15 crank onto M04's output", -1)
  _arrow(ax, (-48, hi_pin.y), (-30, hi_pin.y), colour="black")
  _note(ax, R - 10, hi_pin.y + 2, "rod D17's top on D15: M5x25 + 2 washers down through\nthe top cheek and the ball into "
        "the nut in the arm's slot", -1, colour="black")
  _arrow(ax, (96, lo_pin.y), (78, lo_pin.y), colour="black")
  _note(ax, L, lo_pin.y + 14, "rod D18's top on D16: the same\n(M5x25 + 2 washers into the nut in the slot)", 1, colour="black")
  for s, zp in ((-1, C.HI["foot_z"]), (+1, C.LO["foot_z"])):
    z0, z1 = A._yoke_z(s)
    head_out = z0 if s < 0 else z1  # the pin's head on the foot's outer edge, the nut toward the middle
    _arrow(ax, (head_out + s * 18, ay), (head_out + s * 4, ay), colour="black")
  _note(ax, R - 10, ay + 30, "yoke pins: M5x25 from the foot's outer edge,\na washer each side of the ball,\n"
        "the nut in the yoke's hex pocket (toward the middle)", -1, colour="black")
  _note(ax, L, ay + 22, "yoke pin: the same on the bearing side\n(head on the foot's outer edge)", 1, colour="black")
  for z in (-2.5, 54.5):
    _arrow(ax, (z, A.SOLE_BOT - 22), (z, A.SOLE_TOP + 4))
  _note(ax, L, A.SOLE_BOT - 30, "heel posts: 2x M4x10 each from below", 1)
  _front_axes(ax, "cut through the rods' line (44 mm behind the ankle): both rods hang\nstraight down from the crank pins "
              "to the heel posts' yokes")
  fig.tight_layout(rect=(0, 0, 1, 0.96))
  fig.savefig(out_png, dpi=85)
  plt.close(fig)


# --- picture 2: the side views ------------------------------------------------------------------------------
def _silhouettes(ax, parts: dict[str, cq.Shape], from_motor_side: bool) -> None:
  """Filled outlines seen along the axis, nearest last (painter's order by each part's middle along z)."""
  from matplotlib.collections import PolyCollection

  sgn = -1.0 if from_motor_side else 1.0  # motor side: forward (+x) is on the viewer's left
  order = sorted(parts, key=lambda n: sgn * parts[n].BoundingBox().center.z)  # farthest first
  for n in order:
    m = _mesh(n, parts[n])
    tri = m.vertices[m.faces][:, :, :2].copy()
    tri[:, :, 0] *= sgn
    c = _colour(n)
    ax.add_collection(PolyCollection(tri, facecolors=c, edgecolors=c, linewidths=0.15, alpha=1.0, zorder=2))


def render_sides(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  parts = {k: v for k, v in scene().items() if not k.startswith(("knee M3", "knee axle", "hw "))}
  ay = A.AY
  fig, axes = plt.subplots(1, 2, figsize=(22, 14))
  fig.suptitle("Leg D below the knee at its neutral pose (foot level, knee straight): where every piece goes", fontsize=14)
  cr = C.crank_angle(0, 0)
  hi_pin, lo_pin = C.rod_line(C.HI, cr[0])[0], C.rod_line(C.LO, cr[1])[0]
  for ax, motor_side in zip(axes, (True, False)):
    s = -1.0 if motor_side else 1.0
    _silhouettes(ax, parts, motor_side)
    X = lambda x: s * x  # noqa: E731
    if motor_side:
      labels = {"T3": ((-5, 40), (-110, 110), "T3 (thigh, stays)"), "M03": ((0, 30), (-110, 60), "M03 knee motor"),
                "shin outer": ((0, -40), (-110, -25), "D1 (on M03's output)"),
                "shin mount": ((-48, -60), (-110, -70), "D2: holds M04"),
                "HI motor": ((-95, -79), (125, -10), "M04 calf motor\n(output + crank face OUT)"),
                "crank HI": ((-58, -76), (125, -60), "D15 crank"),
                "rod (outboard)": ((-44, -150), (125, -150), "D17 rod (132 mm)"),
                "shin ankle cheek": ((0, -190), (-110, -175), "D4 outer ankle cheek"),
                "yoke (outboard)": ((-44, ay - 3), (125, ay + 18), "D11 yoke"),
                "heel post (outboard)": ((-44, ay - 45), (125, ay - 45), "D10 heel post"),
                "knuckle": ((12, -228), (-110, -225), "D5 knuckle"), "sole": ((20, -266), (-30, -292), "D8 sole + D9 pad")}
      notes = [((60, -112), (X(hi_pin.x), hi_pin.y), "foot level: D15 points FORWARD,\n~10 deg above level"),
               ((150, -100), (X(-140), -81), "M04's XT30\npoints BACK")]
      title = "seen from the motor side (the outside of the leg, where M02 and M03 are)"
    else:
      labels = {"T4D": ((0, 40), (-110, 110), "T4D (new: knee stop at 100 deg)"),
                "shin inner": ((0, -60), (-110, -40), "D3: holds M05"),
                "LO motor": ((-25, -150), (110, -150), "M05 lower motor\n(output + crank face IN)"),
                "crank LO": ((-35, -128), (-125, -110), "D16 crank"),
                "rod (inboard)": ((-44, -165), (-125, -165), "D18 rod (80 mm)"),
                "shin mount": ((-100, -60), (-125, -20), "D2 + M04 behind"),
                "yoke (inboard)": ((-44, ay - 3), (-125, ay + 18), "D11 yoke"),
                "heel post (inboard)": ((-44, ay - 45), (-125, ay - 45), "D10 heel post"),
                "foot cheek (front)": ((18, -225), (110, -215), "D6 foot cheek (front)"),
                "foot cheek (back)": ((-18, -240), (-50, -292), "D7 (back)"), "sole": ((40, -266), (60, -292), "D8 sole + D9 pad")}
      for px, py in ((22, -36), (-30, 26)):
        ax.annotate("", xy=(X(px), py), xytext=(95, 40), arrowprops=dict(arrowstyle="->", lw=1.4), zorder=31)
      ax.text(95, 40, "T4D's two stop blocks:\nD3's bar must sit\nBETWEEN them", fontsize=10, ha="left", va="center", zorder=31,
              bbox=dict(fc="lightyellow", ec="black", lw=0.6))
      notes = [((-60, -88), (X(lo_pin.x), lo_pin.y), "foot level: D16 points BACK,\n~10 deg above level"),
               ((110, -95), (X(42), -113), "M05's XT30 points\nFORWARD")]
      title = "seen from the bearing side (the inside of the leg, toward the other leg)"
    for n, ((px, py), (tx, ty), t) in labels.items():
      c = _colour(n)
      ax.annotate(t, xy=(X(px), py), xytext=(tx, ty), fontsize=10.5, fontweight="bold", color=c if c != GREY else "#555555",
                  ha="center", va="center", zorder=30, bbox=dict(fc="white", ec=c, lw=0.9, alpha=0.95),
                  arrowprops=dict(arrowstyle="-", color="black", lw=1.0))
    for (tx, ty), (px, py), t in notes:
      ax.annotate(t, xy=(px, py), xytext=(tx, ty), fontsize=10, ha="center", va="center", zorder=30,
                  bbox=dict(fc="lightyellow", ec="black", lw=0.6), arrowprops=dict(arrowstyle="->", lw=1.4))
    ax.text(X(110), 140, "TOE (front) ->" if not motor_side else "<- TOE (front)", fontsize=13, fontweight="bold", ha="center")
    ax.set_aspect("equal")
    ax.set_xlim(-185, 185)
    ax.set_ylim(A.SOLE_BOT - 35, 160)
    ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(title, fontsize=12)
  fig.tight_layout(rect=(0, 0, 1, 0.96))
  fig.savefig(out_png, dpi=80)
  plt.close(fig)


# --- picture 3: close-ups -------------------------------------------------------------------------------------
def render_details(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  parts = scene()
  ay, rx = A.AY, A.RX
  fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(24, 9.5))
  fig.suptitle("Close-ups (black = the M5 screws, nuts and washers; grey = bearings and axles)", fontsize=13)

  # --- foot's middle (z = 26), seen from the bearing side: toe right -----------------------------------------------
  ax = a1
  keep = {k: v for k, v in parts.items() if not any(w in k for w in ("motor", "xt30", "crank", "T3", "T4D", "M03", "knee", "hw "))}
  _cut(ax, keep, [0, 0, 1], [0, 0, A.AZ], (0, 1))
  for n, (x, y) in {"shin inner": (0, -158), "knuckle": (0, -214), "foot cheek (front)": (40, -238),
                    "foot cheek (back)": (-40, -238), "sole": (55, -264), "pad": (-62, -278)}.items():
    _tag(ax, x, y, STYLE[n][0], STYLE[n][1])
  xr = A.FC_X[0] + 7.0
  _arrow(ax, (xr + 30, A.RY), (-xr, A.RY))
  ax.text(xr + 30, A.RY + 16, "roll axle 8x40 (printed D13) from the\ntoe end through D6's 608, D5 and D7's 608;\n"
          "M6 nut (D14) at the heel end", fontsize=FS, color="green", ha="left", va="center")
  for x in (A.CHEEK_INSERTS[0][0], -A.CHEEK_INSERTS[0][0]):
    _arrow(ax, (x, A.SOLE_BOT - 20), (x, A.SOLE_TOP + 4))
  ax.text(-95, A.SOLE_BOT - 28, "foot cheeks: 2x M4x10\neach from below", fontsize=FS, color="green", ha="left")
  ax.annotate("pitch stops: D5's horns meet D3's crown\n(toe up 35 deg / toe down 20 deg)", xy=(-12, -190), xytext=(-95, -140),
              fontsize=FS, ha="left", arrowprops=dict(arrowstyle="->", lw=1.2))
  ax.annotate("roll stops: D5's flat bottom meets\nthe saddle on D6/D7 (15 deg each way)", xy=(4, A.KN_BOT - 1),
              xytext=(22, -300), fontsize=FS, ha="left", arrowprops=dict(arrowstyle="->", lw=1.2))
  ax.text(85, -132, "TOE ->", fontsize=13, fontweight="bold", ha="right")
  ax.set_aspect("equal")
  ax.set_xlim(-100, 100)
  ax.set_ylim(-312, -125)
  ax.grid(alpha=0.2)
  ax.set_title("the foot's middle, seen from the bearing side:\nknuckle D5 on the roll axle between the foot cheeks", fontsize=11)

  # --- D15's fork, cut through its pin, seen from the front ----------------------------------------------------------
  ax = a2
  cr = C.crank_angle(0, 0)
  hi_pin = C.rod_line(C.HI, cr[0])[0]
  near = {k: v for k, v in parts.items() if any(w in k for w in ("HI", "outboard", "shin mount"))}
  _cut(ax, near, [1, 0, 0], [hi_pin.x, 0, 0], (2, 1), skip=("xt30",))
  _tag(ax, 6, -40, "D2", STYLE["shin mount"][1])
  _tag(ax, 6, -92, "M04", "#555555")
  _tag(ax, -36, -90, "D15", STYLE["crank HI"][1])
  _tag(ax, -16, -95, "D17", "goldenrod")
  py, f = hi_pin.y, C.HI["face"]  # motor z -> F z = face - z (the output faces -z)
  stack = (  # (motor z, the part's top edge above the pin, label): from the motor outward
    ((C.NUT_Z[0] + C.NUT_Z[1]) / 2, 4.6, "M5 nut, slid into the slot in D15's arm"),
    ((C.CONE[0] + C.CONE[1]) / 2, 7.0, "cone (part of D15): the ball sits on it"),
    (C.FORK_Z, 9.0, "the rod end's ball (D19 in rod D17)"),
    ((C.CHEEK2[0] + C.CHEEK2[1]) / 2, 8.5, "D15's top cheek"),
    (C.CHEEK2[1] + 1.0, 5.0, "2 M5 washers"),
    (C.CHEEK2[1] + 4.5, 4.25, "M5x25 head (blue threadlocker on Wednesday)"))
  for k, (zm, top, t) in enumerate(stack):
    ty = -32.0 - 5.0 * k  # the part farthest from the labels gets the top row: leaders never cross
    ax.annotate(t, xy=(f - zm, py + top), xytext=(-40, ty), fontsize=FS, ha="left", va="center",
                arrowprops=dict(arrowstyle="-", lw=0.8, color="black"), zorder=20)
  ax.text(-14, -112, "Order: nut into the slot from the side, the ball (in its rod) onto the cone,\nthe screw with its 2 washers "
          "down through the top cheek and the ball into the nut.\nD16 on M05 is the same, mirrored (on the bearing side).",
          fontsize=FS, ha="center", va="center")
  ax.set_aspect("equal")
  ax.set_xlim(16, -98)
  ax.set_ylim(-122, -22)
  ax.grid(alpha=0.2)
  ax.set_xlabel("<- bearing side                    motor side ->", fontsize=10)
  ax.set_title("crank D15's fork, cut through its pin, seen from the front", fontsize=11)

  # --- the outboard yoke from above (y = AY): toe right, the foot's outer edge up ----------------------------------------
  ax = a3
  foot = {k: v for k, v in parts.items() if "outboard" in k and ("yoke" in k or "post" in k or "rod" in k or "hw" in k)}
  _cut(ax, foot, [0, 1, 0], [0, ay, 0], (0, 2), flip=(1.0, -1.0))
  zc = -C.HI["foot_z"]  # the ball's centre in the plot (plot y = -z)
  _tag(ax, rx - 18, zc + 30, "D11 yoke", STYLE["yoke (outboard)"][1])
  _tag(ax, rx - 44, zc - 22, "D10 post", STYLE["heel post (outboard)"][1])
  _tag(ax, rx + 44, zc - 22, "D10 post", STYLE["heel post (outboard)"][1])
  for xy, txt, t in (((rx + 1, zc + 15), (rx + 30, zc + 46), "yoke pin M5x25: head on the\nfoot's OUTER edge"),
                     ((rx - 31, zc + 2), (rx - 50, zc + 46), "back pivot: M5x16 + washer,\nblue threadlocker,\ninto the nut in the yoke"),
                     ((rx + 31, zc + 2), (rx + 52, zc + 18), "front pivot:\nthe same"),
                     ((rx - 2, zc - 7), (rx - 32, zc - 44), "M5 nut in the yoke's hex\npocket (toward the middle)"),
                     ((rx + 3, zc + 2), (rx + 30, zc - 44), "rod end's ball (rod D17\ngoes up out of the page)")):
    ax.annotate(t, xy=xy, xytext=txt, fontsize=FS, ha="center", va="center", arrowprops=dict(arrowstyle="->", lw=1), zorder=20)
  ax.text(rx, zc + 64, "the yoke must swing freely on its two pivots (it follows the rod's lean)", fontsize=FS, ha="center")
  ax.text(rx + 72, zc - 60, "TOE ->", fontsize=13, fontweight="bold", ha="right")
  ax.set_aspect("equal")
  ax.set_xlim(rx - 78, rx + 78)
  ax.set_ylim(zc - 66, zc + 70)
  ax.grid(alpha=0.2)
  ax.set_ylabel("<- middle of the foot          outer edge ->", fontsize=10)
  ax.set_title("the outboard heel post's yoke from above, cut through the pin\n(the inboard one is the same, mirrored)", fontsize=11)
  fig.tight_layout(rect=(0, 0, 1, 0.95))
  fig.savefig(out_png, dpi=85)
  plt.close(fig)


# --- picture 4: the whole rig, the new parts against the ones already built (the builder 2026-12-01) -----------------------
OLD, OLD_MOTOR = "#a6c8e6", "#b8b8b8"


def rig_groups() -> dict[str, tuple[cq.Shape, str, tuple[float, float, float], str]]:
  """name -> (shape in F with the thigh hanging from the rig's hip, colour, exploded offset (F), label)."""
  from humanoid_cad.leg import knee_test as kt

  up = cq.Vector(0, TH.THIGH, 0)
  out = {}
  for n, s in (("L4a", kt.thigh_outer_f()), ("L4b", kt.thigh_inner_f()), ("T1", LINK_D.piece1()), ("T2", LINK_D.piece2())):
    out[n] = (s.translate(up), OLD, (0, 0, 0), n)
  out["M02"] = (kt.motor_f().translate(up), OLD_MOTOR, (0, 0, 0), "M02 hip motor")
  sc = scene()
  out["T3"] = (sc["T3"], OLD, (0, 0, 0), "T3")
  out["M03"] = (sc["M03"], OLD_MOTOR, (0, 0, 0), "M03 knee motor")
  hi_g, lo_g, rod_dy, ank_dy, foot_dy = (0, 0, -115), (0, 0, 105), -70.0, -120.0, -200.0
  group = {  # scene name -> (exploded offset in F (z = toward the bearing side), label)
    "T4D": ((0, 0, 165), "T4D (replaces T4)"), "shin outer": ((0, 0, 45), "D1 (onto M03)"),
    "shin mount": (hi_g, ""), "HI motor": (hi_g, "M04 calf motor in D2"), "crank HI": (hi_g, "D15"), "HI xt30": (hi_g, ""),
    "shin inner": (lo_g, "D3"), "LO motor": (lo_g, "M05 lower motor in D3"), "crank LO": (lo_g, "D16"), "LO xt30": (lo_g, ""),
    "knee 608 (D3)": (lo_g, ""), "pitch 608 (SI)": (lo_g, ""),
    "shin ankle cheek": ((0, ank_dy, -70), "D4"), "pitch 608 (SA)": ((0, ank_dy, -70), ""),
    "knuckle": ((0, ank_dy, 0), "D5 knuckle"), "pitch axle": ((0, ank_dy, -140), "D12 axle"),
  }
  for side, g in (("outboard", hi_g), ("inboard", lo_g)):
    off = (0, rod_dy, g[2])
    group[f"rod ({side})"] = (off, "D17 rod" if side == "outboard" else "D18 rod")
    group[f"rod end at the crank ({side})"] = (off, "")
    group[f"rod end at the foot ({side})"] = (off, "")
  for n, off, lab in (("foot cheek (front)", (40, foot_dy, 0), "D6"), ("roll 608 (front)", (40, foot_dy, 0), ""),
                      ("foot cheek (back)", (-40, foot_dy, 0), "D7"), ("roll 608 (back)", (-40, foot_dy, 0), ""),
                      ("heel post (outboard)", (0, foot_dy, -55), "D10 post"), ("heel post (inboard)", (0, foot_dy, 55), "D10 post"),
                      ("yoke (outboard)", (0, foot_dy + 40, -55), "D11 yoke"), ("yoke (inboard)", (0, foot_dy + 40, 55), "D11 yoke")):
    group[n] = (off, lab)
  group["roll axle"] = ((120, foot_dy, 0), "D13 axle")
  group["sole"] = ((0, foot_dy - 40, 0), "D8 sole")
  group["pad"] = ((0, foot_dy - 62, 0), "D9 pad")
  for n, (off, lab) in group.items():
    out[n] = (sc[n], _colour(n) if n not in ("HI motor", "LO motor") else "#6f6f6f", off, lab)
  return out


def render_rig(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad import preview
  from humanoid_cad.leg import knee_test as kt

  rgb = lambda c: np.array(matplotlib.colors.to_rgb(c))  # noqa: E731
  parts = rig_groups()
  fig = plt.figure(figsize=(22, 15))
  fig.suptitle("The 2-joint rig with leg D's new shin, ankle and foot (left leg). PALE BLUE / LIGHT GREY = already built "
               "and tested (L4a/L4b + M02 hip, thigh T1-T3, knee motor M03). COLOURS = the new parts.\n"
               "Off for good: the stub L4c/L4d and T4 (T4D takes T4's place). The ankle can't hang on the stub: it needs "
               "the new shin D1-D3, which bolts to M03 where L4c was.", fontsize=12)
  for k, exploded in enumerate((False, True)):
    EL, AZ = (12, -58) if not exploded else (10, -28)  # from the front, toward the bearing side (the inside of the leg)
    ax = fig.add_subplot(1, 2, k + 1, projection="3d")
    for n, (s, c, off, lab) in parts.items():
      s2 = s.translate(cq.Vector(*off)) if exploded else s
      w = kt.to_world(s2)
      preview._draw(ax, preview.mesh(w, 0.6), rgb(c), alpha=0.95, elev=EL, azim=AZ)
      if lab and (exploded or c in (OLD, OLD_MOTOR) or n in ("T4D", "shin inner", "shin mount", "knuckle", "sole",
                                                                 "HI motor", "LO motor")):
        bb = w.BoundingBox()
        txt_c = "#2b5d8a" if c in (OLD, OLD_MOTOR) else ("#444444" if "motor" in n else c)
        ax.text(bb.center.x, bb.center.y, bb.zmax + 6, lab, color=txt_c, fontsize=9.5, fontweight="bold", ha="center",
                zorder=100, bbox=dict(fc="white", ec=txt_c, lw=0.6, alpha=0.85))
    lo, hi = (np.array([-120.0, -200.0, -500.0]), np.array([150.0, 170.0, 330.0])) if exploded else \
             (np.array([-130.0, -90.0, -300.0]), np.array([110.0, 120.0, 330.0]))
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(tuple(hi - lo))
    ax.set_axis_off()
    ax.view_init(elev=EL, azim=AZ)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
    fig.text(0.25 + 0.5 * k, 0.905, "put together (foot level, knee straight)" if not exploded else
             "the new parts pulled apart: the shin pieces slide back along the knee axis,\n"
             "the ankle and foot straight up, to where they sit on the left", fontsize=12, ha="center", va="top")
  fig.tight_layout(rect=(0, 0, 1, 0.93))
  fig.savefig(out_png, dpi=85)
  plt.close(fig)


def render_roll_joint(out_png) -> None:
  """Step 12 as a play-by-play picture (the builder, 2026-12-05: D6/D7 look alike and D5's way up wasn't clear): the roll
  joint pulled apart along its axle, then put together, toe to the right."""
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad import preview

  rgb = lambda c: np.array(matplotlib.colors.to_rgb(c))  # noqa: E731
  ry, az = A.RY, A.AZ
  xr = A.FC_X[0] + A.BEARING_W  # the bearings' outer faces: the axle's head and nut sit on their inner races
  axle = A.cyl(A.HEAD_D, (xr, ry, az), (xr + A.HEAD_H, ry, az)).fuse(
      A.cyl(8.0, (xr, ry, az), (xr - 40.0, ry, az))).fuse(A.cyl(6.0, (xr - 40.0, ry, az), (xr - 40.0 - A.THREAD_L, ry, az)))
  hexd = A.NUT_AF / math.cos(math.radians(30))
  nut = (cq.Workplane("YZ").polygon(6, hexd).extrude(A.NUT_H).val().cut(A.cyl(6.0, (-1, 0, 0), (A.NUT_H + 1, 0, 0)))
         .translate(cq.Vector(-xr - A.NUT_H, ry, az)))
  b = A.roll_bearings()
  parts = {  # name -> (shape, colour, exploded x shift, label)
      "D13": (axle, "#7d7d7d", 74.0, "D13 axle\n(the LONG one)"),
      "D6": (A.foot_cheek(+1), STYLE["foot cheek (front)"][1], 30.0, "D6 (toe end)"),
      "608 front": (b["roll 608 (front)"], "#2f2f2f", 30.0, ""),
      "D5": (A.knuckle(), STYLE["knuckle"][1], 0.0, "D5 knuckle"),
      "608 back": (b["roll 608 (back)"], "#2f2f2f", -30.0, ""),
      "D7": (A.foot_cheek(-1), STYLE["foot cheek (back)"][1], -30.0, "D7 (heel end)"),
      "D14": (nut, "#555555", -66.0, "D14 nut"),
  }
  R = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])  # F (x toe, y up, z side) -> plot (x toe, -z, y up): a rotation

  def plot_mesh(s: cq.Shape, dx: float):
    m = preview.mesh(s.translate(cq.Vector(dx, -ry, -az)), 0.15)
    m.vertices = m.vertices @ R.T
    return m

  fig = plt.figure(figsize=(20, 12.5))
  fig.suptitle("Step 12, the roll joint (the foot alone, on the bench). Toe to the RIGHT, looking at the foot's side.\n"
               "Stack from the toe: D13's head | D6 + its 608 | D5's lower end | D7 + its 608 | D14 nut", fontsize=14)
  EL, AZM = 14, -78
  for k, exploded in enumerate((True, False)):
    ax = fig.add_axes((0.0, 0.27, 0.64, 0.6) if exploded else (0.63, 0.27, 0.37, 0.6), projection="3d")
    for n, (s, c, dx, lab) in parts.items():
      m = plot_mesh(s, dx if exploded else 0.0)
      preview._draw(ax, m, rgb(c), alpha=1.0, elev=EL, azim=AZM)
      if lab and exploded:
        lo, hi = m.bounds
        zt = lo[2] - 12 if n in ("D13", "D14") else hi[2] + 5
        ax.text((lo[0] + hi[0]) / 2, lo[1], zt, lab, color="black" if n in ("D13", "D14") else c, fontsize=12,
                fontweight="bold", ha="center", zorder=100, bbox=dict(fc="white", ec=c, lw=0.8, alpha=0.9))
    if exploded:
      ax.quiver(95, 0, 50, -180, 0, 0, color="green", lw=2.5, arrow_length_ratio=0.05)
      ax.text(0, 0, 57, "D13 slides in from the toe end, through everything, to the nut", color="green",
              fontsize=12, ha="center")
      lim = (np.array([-100.0, -22.0, -38.0]), np.array([100.0, 22.0, 62.0]))
    else:
      lim = (np.array([-45.0, -22.0, -38.0]), np.array([45.0, 22.0, 40.0]))
    ax.set_xlim(lim[0][0], lim[1][0]); ax.set_ylim(lim[0][1], lim[1][1]); ax.set_zlim(lim[0][2], lim[1][2])
    ax.set_box_aspect(tuple(lim[1] - lim[0]), zoom=1.05 if exploded else 1.3)
    ax.set_axis_off()
    ax.view_init(elev=EL, azim=AZM)
    ax.set_title("pulled apart along the axle" if exploded else "put together", fontsize=14, y=0.97)
    ax.text(lim[1][0] - 5, 0, lim[0][2] + 2, "TOE ->", fontsize=13, fontweight="bold", ha="right")
  notes = (
      "1. D5, the knuckle: round end UP (its side-to-side hole is for the pitch axle D12 in step 18, not now).\n"
      "    Its chunky WEDGE horn points to the TOE, the tall thin FIN to the HEEL. D13 goes through its lower block.\n"
      "2. D6 goes at the toe end, D7 at the heel end. Each one's 608 faces D5, and their low 'feet' point at each other\n"
      "    under D5: together they make the sloped saddle D5 rocks on.\n"
      "3. D13 = the LONGER printed axle (40 mm shaft). D12, the shorter one, waits for step 18. D14 = the printed nuts\n"
      "    (2 needed, 1 spare). D15 is the carbon crank, not a nut.\n"
      "4. Push D13 from the toe: through D6's 608, D5, D7's 608. Spin D14 onto the heel end, finger-snug only:\n"
      "    D5 must still rock side to side, about 15 deg each way, until its flat bottom lands on the saddle.\n"
      "5. D6 and D7 are mirror images (they look the same). The check: stand the joint on the sole D8 (step 13).\n"
      "    All 4 screw holes line up only when D6 is at the toe; if they're ~1 mm off, swap D6 and D7.")
  fig.text(0.03, 0.03, notes, fontsize=12, va="bottom", ha="left", family="monospace",
           bbox=dict(fc="#f7f7f7", ec="#999999"))
  fig.savefig(out_png, dpi=90)
  plt.close(fig)


def render_all(out_dir) -> None:
  from pathlib import Path

  out_dir = Path(out_dir)
  render_roll_joint(out_dir / "L2_leg_D_step12_roll_joint.png")
  render_cuts(out_dir / "L2_leg_D_assembly.png")
  render_sides(out_dir / "L2_leg_D_assembly_sides.png")
  render_details(out_dir / "L2_leg_D_assembly_details.png")
  render_rig(out_dir / "L2_leg_D_on_rig.png")


if __name__ == "__main__":
  import sys

  render_all(sys.argv[1])
