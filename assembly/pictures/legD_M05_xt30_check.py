"""Usage: ./cad/run python ../hardware/pictures/legD_M05_xt30_check.py [out.png]  (from the repo root: ./cad/run cds into cad)
Where M05's XT30 plug comes out of D3, drawn to match the builder's bench photo (knee end bottom-right).
Made 2026-12-03 in chat with the builder."""
import math, sys, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from humanoid_cad import preview, rs01
from humanoid_cad.leg import calf as C, shin_pr as SP

ROT = math.radians(207.0)  # F (x, y) seen from the bearing side, turned so the knee is bottom-right like the builder's photo
R = np.array([[math.cos(ROT), -math.sin(ROT)], [math.sin(ROT), math.cos(ROT)]])
def proj(m):
    tri = m.vertices[m.faces][:, :, :2] @ R.T
    return tri
fig, ax = plt.subplots(figsize=(7.5, 9))
d3 = preview.mesh(SP.si(), 0.3)
motor = preview.mesh(C.place(rs01.static_body(), C.LO), 0.5)
plug = preview.mesh(SP.xt30(C.LO, SP.LO_J), 0.2)
for m, col, z in ((d3, "#4a4a4a", 1), (motor, "#9aa0a6", 2), (plug, "#d62728", 3)):
    ax.add_collection(PolyCollection(proj(m), facecolors=col, edgecolors="none", zorder=z))
def pt(x, y): return R @ np.array([x, y])
for (x, y), t in (((0, 0), "KNEE end\n(big round end)"), ((0, -205), "ANKLE end\n(small cheek)")):
    p = pt(x, y); ax.annotate(t, p, xytext=p + (pt(x, y) - pt(-8.75, -131)) * 0.45, fontsize=11, ha="center",
                              arrowprops=dict(arrowstyle="->"))
c = pt(C.LO["x"], C.LO["y"])
for v, t, col in (((40, 0), "toe (forward)", "tab:blue"), ((0, 40), "up the leg", "tab:green")):
    e = c + R @ np.array(v) * 1.6
    ax.annotate("", e, c, arrowprops=dict(arrowstyle="-|>", color=col, lw=2), zorder=5)
    ax.text(*(e + (e - c) * 0.12), t, color=col, fontsize=11, ha="center", va="center", zorder=5)
for th in (0.0, 40.0, 80.0, 280.0, 320.0):  # D3's 5 M3 holes for M05 (F angles from the toe toward the knee)
    q = pt(C.LO["x"] + 36.5 * math.cos(math.radians(th)), C.LO["y"] + 36.5 * math.sin(math.radians(th)))
    ax.plot(*q, "o", ms=9, mfc="white", mec="black", zorder=7)
q = pt(C.LO["x"] + 36.5, C.LO["y"]); ax.annotate("middle screw hole\n(points at the toe)", q, xytext=q + np.array([-95, 25]),
    fontsize=10, ha="center", arrowprops=dict(arrowstyle="->"), zorder=7)
xb = plug.bounds; pc = pt((xb[0][0] + xb[1][0]) / 2, (xb[0][1] + xb[1][1]) / 2)
ax.annotate("M05's XT30 plug (red):\nbetween the middle hole and\nthe next one toward the knee", pc, xytext=pc + np.array([-40, -75]), color="#d62728", fontsize=11,
            ha="center", arrowprops=dict(arrowstyle="->", color="#d62728"), zorder=6)
ax.set_aspect("equal"); ax.autoscale_view(); ax.margins(0.32); ax.axis("off")
ax.set_title("D3 + M05 from the bearing side (output facing you),\nturned to match your photo", fontsize=12)
fig.tight_layout(); fig.savefig(sys.argv[1] if len(sys.argv) > 1 else __file__.replace(".py", ".png"), dpi=110)
