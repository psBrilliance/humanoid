"""Top-down sketch of the rig's hip (looking down on L4b, motor M02 underneath): where T1/T2 must sit."""
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon, Wedge, Circle

from humanoid_cad import preview, rs01
from humanoid_cad.leg import knee_test as kt
from humanoid_cad.leg import thigh as th

K = kt.KNEE


def loops(shape, z):
  import trimesh
  m = preview.mesh(shape, 0.2)
  segs = trimesh.intersections.mesh_plane(m, plane_normal=[0, 0, 1], plane_origin=[0, 0, z])[:, :, :2]
  key = lambda p: (round(p[0], 3), round(p[1], 3))
  adj = {}
  for i, (a, b) in enumerate(segs):
    adj.setdefault(key(a), []).append((i, 1))
    adj.setdefault(key(b), []).append((i, 0))
  used, out = set(), []
  for i in range(len(segs)):
    if i in used:
      continue
    used.add(i)
    pts = [segs[i][0], segs[i][1]]
    while True:
      nxt = [(j, e) for j, e in adj.get(key(pts[-1]), []) if j not in used]
      if not nxt:
        break
      j, e = nxt[0]
      used.add(j)
      pts.append(segs[j][e])
    out.append(np.array(pts))
  return out


def draw(ax, shape, z, fc, ec, alpha=0.35, lw=1.3, ls="-", z_order=1):
  ls_ = loops(shape, z)
  if not ls_:
    return
  areas = [abs(0.5 * np.sum(l[:-1, 0] * l[1:, 1] - l[1:, 0] * l[:-1, 1])) for l in ls_]
  big = int(np.argmax(areas))
  for i, l in enumerate(ls_):
    if i == big and fc is not None:
      ax.add_patch(Polygon(l, closed=True, fc=fc, ec="none", alpha=alpha, zorder=z_order))
    ax.plot(l[:, 0], l[:, 1], color=ec, lw=lw, ls=ls, zorder=z_order + 0.5)


L4a, L4b = kt.thigh_outer_f(), kt.thigh_inner_f()
T1, T2 = th.LINK.piece1(), th.LINK.piece2()
stops = K.stops()
hw = K.hardware()

fig, axes = plt.subplots(1, 2, figsize=(15, 9.2))
fig.suptitle("The rig's hip seen from above: L4b on top, M02 underneath (as you held it in the photos)", fontsize=14)

for ax, q, title, good in ((axes[0], 250.0, "YOUR PHOTOS: the thigh is on the wrong side of the stop blocks", False),
                           (axes[1], 0.0, "RIGHT: the thigh hangs away from the column, between the 2 stop blocks", True)):
  # parent (fixed): L4a ring + beam, column, stops, M3 heads
  draw(ax, L4a, 2.0, "#9ecae1", "#3182bd", alpha=0.45, z_order=1)
  draw(ax, L4b, 25.0, "#3182bd", "#08519c", alpha=0.7, z_order=6)  # the column (L4a -> L4b)
  for n, s in stops.items():
    draw(ax, s, 42.0, "#6a3d9a", "#3f007d", alpha=0.85, z_order=7)
  for n, s in hw.items():
    if n.startswith("M3 head"):
      t = float(n.split()[-1])
      x, y = rs01.polar(rs01.BOLT_CIRCLE_D / 2, t)
      ax.add_patch(Circle((x, y), 3.5, fc="black", ec="white", lw=0.8, zorder=8))
  # the thigh (T1 + T2) at q
  col = "#2ca02c" if good else "#d62728"
  for s, z in ((T1, 11.0), (T2, 42.0)):
    draw(ax, K.child_pose(s, q), z, col, col, alpha=0.25, lw=1.6, ls="-" if good else "--", z_order=4)
  # swing window
  a0, a1 = 270 - K.q_max, 270 - K.q_min  # directions the thigh points at the two stops
  ax.add_patch(Wedge((0, 0), 150, a0, a1, width=100, fc="#2ca02c", alpha=0.08, ec="none", zorder=0))
  for a in (a0, a1):
    ax.plot([50 * math.cos(math.radians(a)), 150 * math.cos(math.radians(a))],
            [50 * math.sin(math.radians(a)), 150 * math.sin(math.radians(a))], color="#2ca02c", lw=0.8, ls=":", zorder=0)
  ax.text(-100, -80, "the thigh's\nswing zone (115 deg):\nno screws in here", color="#2ca02c", fontsize=10, ha="center")
  ax.add_patch(Circle((0, 0), 4.0, fc="white", ec="black", lw=1.0, zorder=9))
  ax.set_aspect("equal")
  ax.set_xlim(-170, 170)
  ax.set_ylim(-175, 130)
  ax.set_xticks([]); ax.set_yticks([])
  ax.set_title(title, fontsize=12, color=col, fontweight="bold")

# labels (left panel)
ax = axes[0]
ax.annotate("column (L4a -> L4b)", xy=(0, 66), xytext=(-150, 112), fontsize=10, color="#08519c",
            arrowprops=dict(arrowstyle="->", color="#08519c"))
ax.annotate("L4a's beam\n(goes to the vice)", xy=(10, 80), xytext=(40, 112), fontsize=10, color="#3182bd",
            arrowprops=dict(arrowstyle="->", color="#3182bd"))
ax.annotate("5 M3 screw heads\n(M02 into L4a)", xy=rs01.polar(36.5, 0), xytext=(70, -90), fontsize=10,
            arrowprops=dict(arrowstyle="->"))
for a in (axes[0], axes[1]):
  a.annotate("stop blocks (on L4b)", xy=(-30, 31), xytext=(-165, 62), fontsize=10, color="#3f007d",
             arrowprops=dict(arrowstyle="->", color="#3f007d"))
  a.annotate("", xy=(26, -38), xytext=(-100, 58), arrowprops=dict(arrowstyle="->", color="#3f007d"))
ax.text(10, -150, "T1/T2 (dashed) sit over the screw heads,\nand the stop blocks are on the other side,\n"
        "so they never catch it", color="#d62728", fontsize=10.5, ha="center")
ax = axes[1]
ax.text(0, 105, "the screws and the column are all up here,\nout of the thigh's way", fontsize=10.5, ha="center")
ax.text(60, -165, "T1/T2 hang down, the same way\nL4c/L4d hung on the knee test", color="#2ca02c", fontsize=10.5, ha="center")
fig.tight_layout()
fig.savefig(sys.argv[1], dpi=85)
print("saved", sys.argv[1])
