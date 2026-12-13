import importlib.util, numpy as np, cadquery as cq, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from humanoid_cad.leg import calf as C
spec = importlib.util.spec_from_file_location("calf_old", __import__("pathlib").Path(__file__).resolve().with_name("calf_before_fork_2026_12_07.py"))
old = importlib.util.module_from_spec(spec); spec.loader.exec_module(old)
m = C.HI
side = C.rod_side(m)
tip = m["arm"] * C.R_C
def outline(body, z):
  slab = cq.Solid.makeBox(200, 200, 0.1, cq.Vector(-100, -100, z - 0.05))
  sec = body.intersect(slab)
  segs = []
  for f in sec.Faces():
    if f.normalAt().z > 0.99:
      w = f.outerWire()
      pts = [w.positionAt(t) for t in np.linspace(0, 1, 400)]
      segs.append(np.array([[p.x, p.y] for p in pts]))
  return segs
fig, axs = plt.subplots(1, 2, figsize=(13, 6.5))
for ax, (mod, title) in zip(axs, ((old, "PRINTED (before 12-07): the head can't reach the pin"), (C, "NEW: free circle round the pin, back wall 1.5 mm off the head"))):
  body = mod.crank_body(m["arm"], side)
  for s in outline(body, C.FORK_Z):
    ax.fill(s[:, 0], s[:, 1], color="#555555", alpha=0.45, lw=0)
    ax.plot(s[:, 0], s[:, 1], color="#222222", lw=1.2)
  ax.add_patch(Circle((tip, 0), 9.1, fill=False, ec="#c0392b", lw=2.5, ls="-"))
  ax.add_patch(Circle((tip, 0), 2.75, fill=True, fc="#1f4e9c"))
  ax.plot([tip, tip], [side * 9.1, side * 35], color="#c0392b", lw=8, alpha=0.5, solid_capstyle="butt")
  ax.text(tip, side * 30, "rod", ha="center", va="center", fontsize=10)
  ax.set_aspect("equal"); ax.set_xlim(-26, 52); ax.set_ylim(-30 * side, 38 * side) if side < 0 else ax.set_ylim(-30, 38)
  ax.set_title(title, fontsize=11); ax.set_xticks([]); ax.set_yticks([])
  ax.add_patch(Circle((0, 0), 22.0, fill=False, ec="#888888", lw=1, ls="--"))
  ax.text(0, 0, "hub on the motor\n(below this cut)", ha="center", va="center", fontsize=9, color="#666666")
  if mod is old:
    ax.annotate("back wall 5 mm\nfrom the pin + block\npast it: the head\n(red, 18.2) runs into them", xy=(tip + 4, -side * 6), xytext=(tip - 30, -side * 22),
                fontsize=9, arrowprops=dict(arrowstyle="->"))
  else:
    ax.annotate("back wall now starts\n10.6 from the pin\n(still 10 mm deep)", xy=(tip, -side * 11), xytext=(tip - 30, -side * 22),
                fontsize=9, arrowprops=dict(arrowstyle="->"))
fig.suptitle("D15 / D16 crank fork, cut through the middle of the ball (looking down the pin). Grey = the crank between its two cheeks,\n"
             "red ring = the steel rod end's head (18.2 measured), blue = the M5 pin", fontsize=11)
fig.tight_layout()
fig.savefig(__import__("pathlib").Path(__file__).resolve().with_name("D15_fork_old_vs_new.png"), dpi=90)
print("ok")
