"""Proposed hip cable route, drawn on the assembly (left leg, neutral)."""
import math, numpy as np, cadquery as cq, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from humanoid_cad.leg import hip as H

CAB = {"cable3": "#00a651", "cable4": "#00a651", "cable_pitch": "#ff7f0e", "cable_roll": "#d62728", "cable_free": "#7ad67a",
       "bridge": "#e7298a"}
_orig = H._colour
H._colour = lambda k: next((c for p, c in CAB.items() if k.startswith(p)), None) or _orig(k)

def tube(pts, r):
  s = None
  for a, b in zip(pts[:-1], pts[1:]):
    a, b = np.array(a, float), np.array(b, float); v = b - a; L = np.linalg.norm(v)
    c = cq.Solid.makeCylinder(r, L, cq.Vector(*a), cq.Vector(*(v / L))).fuse(cq.Solid.makeSphere(r, cq.Vector(*b)))
    s = c if s is None else s.fuse(c)
  return s

parts = H._visible({k: s for k, (s, b) in H.assembly().items() if b != "pelvis"}, thigh_full=False)
y0 = 2.75
cables = {
  "cable3 thigh (knee + 2 ankles)": [(2, y0, -140), (2, y0, -30)],
  "cable_free pitch loop": [(2, y0, -30), (2, y0, 10)],
  "cable3 bridge": [(2, y0, 10), (9, y0, 14), (16, y0, 22)],
  "cable_free roll loop": [(16, y0, 22), (16, 0, 53)],
  "cable4 yaw link": [(16, 0, 53), (28, 0, 60), (52, 0, 60)],
  "cable_free yaw loop": [(52, 0, 60), (70, 0, 66), (78, 0, 90), (70, 0, 112)],
  "cable_pitch motor": [(50, 58, 15), (46, 40, 24), (32, 12, 26), (16, y0, 22)],
  "cable_roll motor": [(-82, -7, 100), (-82, -7, 125), (-70, -7, 150)],
}
for k, pts in cables.items():
  parts[k] = tube(pts, 4.0 if "free" not in k else 3.5)
# the new bridge (roll link): bar across the front H1 -> H2 + a tongue back under H7 between the thigh plates
parts["bridge bar"] = cq.Solid.makeBox(20, 52, 12, cq.Vector(26, -30, 20))
parts["bridge tongue"] = cq.Solid.makeBox(22, 11, 8, cq.Vector(-4, y0 - 5.5, 4))
parts = {k: v for k, v in parts.items() if not k.startswith(("H8", "H9", "H10", "yaw motor", "6808"))}

lo, hi = np.array([-95.0, -60.0, -95.0]), np.array([85.0, 70.0, 155.0])
fig = plt.figure(figsize=(20, 12))
views = [(18, 28, "from the front, outboard side (the cables run up behind the pink bridge)"), (8, -90, "from the inboard side, H2 + inner thigh + H4 hidden")]
for i, (el, az, title) in enumerate(views):
  ax = fig.add_axes((0.0 + 0.5 * i, 0.06, 0.5, 0.84), projection="3d")
  show = parts if i == 0 else {k: v for k, v in parts.items() if not k.startswith(("H2", "thigh inner", "H4", "pitch axle"))}
  H._draw(ax, show, el, az, lo, hi)
  fig.text(0.25 + 0.5 * i, 0.9, title, fontsize=12, ha="center")
fig.suptitle("Proposed cable route (left leg). GREEN = knee + ankle cables (3, then 4 with the pitch motor's), pale green = free "
             "slack loops at each joint,\nORANGE = pitch motor's cable (motor turned so its plug faces forward), RED = roll motor's "
             "cable, PINK = new bridge piece across the front of the roll link", fontsize=11)
fig.savefig(__import__("pathlib").Path(__file__).with_suffix(".png"), dpi=75)
print("ok")
