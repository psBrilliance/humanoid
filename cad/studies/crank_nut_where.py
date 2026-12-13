"""Where the M5 nut goes in the D15/D16 crank: a cut through the pin, square to the arm (2026-12-07, the builder asked)."""
import numpy as np, cadquery as cq, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyArrowPatch
from humanoid_cad.leg import calf as C

m = C.HI
side = C.rod_side(m)
body = C.crank_body(m["arm"], side)
tip = m["arm"] * C.R_C
slab = cq.Solid.makeBox(0.1, 200, 200, cq.Vector(tip - 0.05, -100, -100))
sec = body.intersect(slab)
fig, ax = plt.subplots(figsize=(12, 7.5))
ax.add_patch(Rectangle((-30, -6), 62, 4, fc="#cccccc", ec="none"))
ax.text(31, -4.3, "motor below (the hub bolts onto its output, behind this cut)", fontsize=9, color="#555", ha="right")
for f in sec.Faces():
  if abs(f.normalAt().x) > 0.99:
    w = f.outerWire()
    pts = np.array([[side * p.y, p.z] for p in (w.positionAt(t) for t in np.linspace(0, 1, 600))])
    ax.fill(pts[:, 0], pts[:, 1], color="#3d3d3d", alpha=0.85, lw=0)
    ax.plot(pts[:, 0], pts[:, 1], color="#111", lw=1)
z0 = C.FORK_Z
# rod end: housing (silver) round the ball (gold), the rod going off to the right (the rod's side)
ax.add_patch(Rectangle((-C.ROD_END_R, z0 - 3), 2 * C.ROD_END_R, 6, fc="#c8c8c8", ec="#777", zorder=3))
ax.add_patch(Rectangle((-5.2, z0 - 4), 10.4, 8, fc="#d4a017", ec="#8a6a0a", zorder=4))
ax.add_patch(Rectangle((C.ROD_END_R, z0 - 2.5), 22, 5, fc="#c8c8c8", ec="#777", zorder=3))
ax.text(C.ROD_END_R + 11, z0, "rod end + rod", ha="center", va="center", fontsize=9, zorder=5)
# nut in its pocket (orange), its slot to the back face
hexd = (C.NUT_AF + 0.3) / np.cos(np.pi / 6)
ax.add_patch(Rectangle((-C.NUT_AF / 2, C.NUT_Z[0] + 0.15), C.NUT_AF, C.NUT_T - 0.3, fc="#ff8c1a", ec="#a04a00", lw=1.5, zorder=4))
# screw + 2 washers (blue)
top = C.CHEEK2[1]
ax.add_patch(Rectangle((-5, top), 10, 2.0, fc="#9ecae1", ec="#3182bd", zorder=4))
ax.add_patch(Rectangle((-4.25, top + 2.0), 8.5, 5.0, fc="#1f4e9c", ec="#0b2a5c", zorder=4))
ax.add_patch(Rectangle((-2.5, top + 2.0 - 25.0), 5.0, 25.0, fc="#1f4e9c", ec="#0b2a5c", alpha=0.9, zorder=5))
# arrow: the nut slides in from the back face, along the slot
yb = -C.FAR
ax.add_patch(FancyArrowPatch((yb - 7, (C.NUT_Z[0] + C.NUT_Z[1]) / 2), (-C.NUT_AF / 2 - 0.5, (C.NUT_Z[0] + C.NUT_Z[1]) / 2),
                             arrowstyle="-|>", mutation_scale=22, lw=2.5, color="#d62728", zorder=6))
ax.text(-33, 4.2, "1. M5 nut, lying flat, slides in from the BACK\n    face of the bottom layer, along the slot,\n    until it sits under the hole",
        fontsize=10, color="#d62728", va="top", zorder=7)
ax.annotate("2. eye of the rod end in from the open side,\n    ball on the cone, holes lined up", xy=(4, z0 + 4.5), xytext=(13, 30),
            fontsize=10, arrowprops=dict(arrowstyle="->"))
ax.annotate("3. M5 x 25 + 2 washers down through the top,\n    the ball and the cone, into the nut", xy=(4.3, top + 4), xytext=(13, 39),
            fontsize=10, arrowprops=dict(arrowstyle="->"), color="#1f4e9c")
ax.annotate("the C's back wall", xy=(-15.5, 17), xytext=(-31, 26), fontsize=10, arrowprops=dict(arrowstyle="->"))
ax.annotate("bottom layer (the arm):\nthe nut's slot runs through it", xy=(-15, 9.3), xytext=(-31, 15.5), fontsize=10,
            arrowprops=dict(arrowstyle="->"))
ax.set_aspect("equal"); ax.set_xlim(-34, 36); ax.set_ylim(-6, 44)
ax.set_xticks([]); ax.set_yticks([])
ax.set_title("D15 / D16 crank cut through the screw, looking along the arm: motor at the bottom, the rod going off to the right\n"
             "(dark = the crank; orange = the nut in its pocket; the slot is the dark-free channel from it to the back face)", fontsize=11)
fig.tight_layout()
fig.savefig(__import__("pathlib").Path(__file__).resolve().with_name("D15_crank_nut.png"), dpi=90)
print("ok")
