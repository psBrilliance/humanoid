"""How to clamp the 2-joint rig so the hip lifts the leg's weight: seen along the motor shafts (from L4b's side)."""
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from matplotlib.patches import Polygon, Rectangle, Arc, FancyArrowPatch

from humanoid_cad import preview
from humanoid_cad.leg import knee_test as kt
from humanoid_cad.leg import thigh as th

K = kt.KNEE
ZS = (-30.0, -20.0, -10.0, 2.0, 11.0, 25.0, 42.0, 52.0)


def loops(m, z):
  segs = trimesh.intersections.mesh_plane(m, plane_normal=[0, 0, 1], plane_origin=[0, 0, z])
  if len(segs) == 0:
    return []
  segs = segs[:, :, :2]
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


def silhouette(ax, shape, fc, ec, alpha=1.0, lw=0.8, z_order=2):
  m = preview.mesh(shape, 0.3)
  for z in ZS:
    for l in loops(m, z):
      area = abs(0.5 * np.sum(l[:-1, 0] * l[1:, 1] - l[1:, 0] * l[:-1, 1]))
      if area > 30:
        ax.add_patch(Polygon(l, closed=True, fc=fc, ec=ec, lw=lw, alpha=alpha, zorder=z_order))


fixed = {"L4a": kt.thigh_outer_f(), "L4b": kt.thigh_inner_f(), "M02": kt.motor_f()}
leg = th.rig2_below_hip()

fig, ax = plt.subplots(figsize=(11, 11))
# the swing zone
R = 330
ax.add_patch(Polygon([(0, 0)] + [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a))) for a in np.linspace(-95, -270 + 110 + 360 - 360 + 0, 2)],
                     closed=True, fc="none", ec="none"))
angs = np.linspace(270 - 110 - 2, 275, 60)  # directions the leg points over its range (deg, from +x)
ax.add_patch(Polygon([(0, 0)] + [(R * math.cos(math.radians(a)), R * math.sin(math.radians(a))) for a in angs], closed=True,
                     fc="#2ca02c", alpha=0.08, ec="#2ca02c", lw=0.8, ls=":", zorder=0))
# vice: jaws on the top 20 mm of L4a's beam, the body off to the right
ax.add_patch(Rectangle((-30, 64), 180, 40, fc="#7f7f7f", ec="black", lw=1.0, zorder=5))
ax.add_patch(Rectangle((60, -60), 80, 124, fc="#bdbdbd", ec="black", lw=1.0, zorder=1))
ax.text(60, 84, "vice jaws: grip only the\ntop 20 mm of L4a's beam", fontsize=10, ha="center", va="center", color="white", zorder=6)
ax.text(100, -20, "vice body\n(keep the\nleg off it)", fontsize=9.5, ha="center", va="center", zorder=2)
ax.plot([60, 380], [-62, -62], color="saddlebrown", lw=4, zorder=1)
ax.text(260, -50, "bench top", color="saddlebrown", fontsize=10)
ax.plot([60, 60], [-62, -380], color="saddlebrown", lw=1, ls="--", zorder=1)
ax.text(66, -370, "bench edge", color="saddlebrown", fontsize=9.5, rotation=90, va="bottom")
# the rig
for s in fixed.values():
  silhouette(ax, s, "#6baed6", "#08519c", z_order=3)
for q, a, col in ((110.0, 0.25, "#2ca02c"), (90.0, 0.25, "#2ca02c"), (0.0, 1.0, "#2ca02c")):
  for n, s in leg.items():
    silhouette(ax, K.child_pose(s, q), col if q == 0 else "none", col, alpha=a if q else 1.0, lw=0.8 if q == 0 else 1.0,
               z_order=4 if q == 0 else 3)
ax.annotate("", xy=(-300, 60), xytext=(-12, -300),
            arrowprops=dict(arrowstyle="->", color="#2ca02c", lw=2, connectionstyle="arc3,rad=-0.45"))
ax.text(-330, -330, "the leg hangs here at the start;\nthe test lifts it out to the side,\nto 20 deg above level (the stop)",
        color="#2ca02c", fontsize=10.5)
ax.text(-330, 120, "keep this whole quarter-circle\n(about 35 cm) open: no vice, bench or wall", color="#2ca02c", fontsize=10.5)
ax.text(-25, 30, "M02", fontsize=9, ha="right")
ax.annotate("motor shafts level (pointing at you);\nL4a's beam points UP into the jaws,\nthe motor and leg hang BELOW them", xy=(0, 0), xytext=(160, 150), fontsize=10.5,
            arrowprops=dict(arrowstyle="->"))
ax.set_aspect("equal")
ax.set_xlim(-380, 380)
ax.set_ylim(-400, 220)
ax.set_xticks([]); ax.set_yticks([])
ax.set_title("2-joint rig in the vice, seen along the motor shafts from L4b's side\n"
             "(from M02's side it's mirrored: the leg lifts out to the right)", fontsize=12)
fig.tight_layout()
fig.savefig(sys.argv[1], dpi=80)
print("saved", sys.argv[1])
