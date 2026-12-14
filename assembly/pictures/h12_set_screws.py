"""How H12 (the bench vise arm) holds H8's post: the post has NO holes; two M4 screws go up through inserts in H12's
rails and press on the post's flat underside, squeezing it up against H12's roof. Front section through the screws +
side view. Numbers from the CAD (leg/hip.py: POST, ARM_GAP, ARM_WALL, ARM_RAIL, ARM_SET, ARM_X0, ARM_Z0).
Run: python3 assembly/pictures/h12_set_screws.py"""
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

POST_X, POST_Y, POST_Z = (42.0, 86.0), (-20.0, 20.0), (102.5, 150.5)  # H8's post (L)
GAP_Y, GAP_Z, WALL = 0.3, 0.2, 6.0
RAIL_IN, RAIL_T = 10.0, 12.0
SET = ((75.0, 15.0), (75.0, -15.0))  # the two M4 screws (x, y)
X0, Z0_ARM = 44.0, 125.0
PY, PZ0, PZ1 = POST_Y[1] + GAP_Y, POST_Z[0] - GAP_Z, POST_Z[1] + GAP_Z
YO, Z0, Z1 = PY + WALL, PZ0 - RAIL_T, PZ1 + WALL
X1 = POST_X[1] + GAP_Y + WALL
H8, H12, SCREW, INSERT = "#6a51a3", "#bcbddc", "#555555", "#d4a017"


def box(ax, x0, x1, y0, y1, c, **k):
  ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=c, edgecolor="k", lw=0.8, **k))


def screw(ax, u):
  box(ax, u - 2.8, u + 2.8, Z0, Z0 + 9.0, INSERT)  # the brass insert, pressed in from below
  box(ax, u - 2.0, u + 2.0, Z0 - 2.0, PZ0 + GAP_Z, SCREW)  # the screw's shank, its tip on the post
  box(ax, u - 3.5, u + 3.5, Z0 - 6.0, Z0 - 2.0, SCREW)  # its head, under the rail
  ax.annotate("", xy=(u, POST_Z[0] + 9), xytext=(u, POST_Z[0] + 1), arrowprops=dict(arrowstyle="-|>", color="crimson", lw=2))


fig, (a, b) = plt.subplots(1, 2, figsize=(14, 6.5))
# front section through the screws (x 75): y across, inboard to the left
box(a, -60, -YO, Z0_ARM, Z1, H12)
a.text(-44, (Z0_ARM + Z1) / 2, "arm to the vise\n(inboard)", ha="center", va="center", fontsize=9)
for y0, y1, z0, z1 in ((-YO, YO, PZ1, Z1), (-YO, -PY, Z0, PZ1), (PY, YO, Z0, PZ1), (-PY, -RAIL_IN, Z0, PZ0), (RAIL_IN, PY, Z0, PZ0)):
  box(a, y0, y1, z0, z1, H12)
box(a, *POST_Y, *POST_Z, H8)
a.text(0, 127, "H8's post\nNO holes in it", ha="center", va="center", color="white", fontsize=11, fontweight="bold")
for _x, y in SET:
  screw(a, y)
a.text(0, Z1 + 3, f"H12's roof: the post is pushed up against it (the {GAP_Z} mm gap closes)", ha="center", fontsize=9)
a.text(0, Z0 - 13, "2 x M4 screws up through the inserts in H12's rails:\ntighten BOTH firmly and evenly; the tips press on the post",
       ha="center", va="top", fontsize=9, color="crimson")
a.set_title("From the FRONT, cut through the two screws")
a.set_xlim(-62, 40)
a.set_ylim(Z0 - 26, Z1 + 8)
# side view: x across, the front to the right
box(b, X0, X1, PZ1, Z1, H12)
box(b, POST_X[1] + GAP_Y, X1, Z0, PZ1, H12)
box(b, X0, POST_X[1] + GAP_Y, Z0, PZ0, H12)
box(b, *POST_X, *POST_Z, H8)
b.text(sum(POST_X) / 2 - 6, 127, "H8's post", ha="center", va="center", color="white", fontsize=11, fontweight="bold")
screw(b, SET[0][0])
b.text(X1 + 2, (Z0 + Z1) / 2, "front wall:\nthe post slides in\nuntil it touches", va="center", fontsize=9)
b.text(POST_X[0] - 3, (Z0 + Z1) / 2, "open back\n(H8's ring,\nthe hip below)", ha="right", va="center", fontsize=9)
b.text(sum(POST_X) / 2, Z0 - 13, "both screws sit on this line, 11 mm from the front:\nthe back of the post is held only by the fit",
       ha="center", va="top", fontsize=9)
b.set_title("From the SIDE (the leg's front to the right)")
b.set_xlim(X0 - 30, X1 + 30)
b.set_ylim(Z0 - 26, Z1 + 8)
for ax in (a, b):
  ax.set_aspect("equal")
  ax.axis("off")
fig.suptitle("H12 holds H8's post with two push screws (no holes in the post: by design)", fontsize=13)
fig.tight_layout()
out = pathlib.Path(__file__).with_suffix(".png")
fig.savefig(out, dpi=110)
print(out)
