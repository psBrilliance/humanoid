"""H11 as it prints (side view): where the slicer needs supports (2026-12-10: the trough arm starts 8 mm off the bed).
Run: ./cad/run python assembly/pictures/H11_supports.py (after the hip stage is built)."""
import numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
m = trimesh.load(str(__import__("pathlib").Path(__file__).resolve().parents[2] / "prints/hip/left/H11_hip_cable_bridge.stl"))
tri = m.triangles
fig, ax = plt.subplots(figsize=(8, 6), dpi=130)
ax.add_collection(PolyCollection(tri[:, :, [0, 2]], facecolor="#4a7fc1", edgecolor="#4a7fc1", linewidth=0.2, zorder=2))
# support zone: from the bed straight up to the part's lowest point at each x (exact cross-sections)
xs = np.linspace(21.5, 40.8, 80)
tops = []
for x in xs:
  segs = trimesh.intersections.mesh_plane(m, plane_normal=[1, 0, 0], plane_origin=[x, 0, 0])
  tops.append(segs[:, :, 2].min() if len(segs) else np.nan)
tops = np.array(tops)
ax.fill_between(xs, 0, tops, where=tops > 0.5, color="#e8833a", alpha=0.75, hatch="//", edgecolor="#a04a10", linewidth=0, zorder=0)
ax.axhline(0, color="k", lw=2)
ax.text(30.5, 2.5, "supports here\n(build plate only)", ha="center", fontsize=10, color="#3a1a02", weight="bold", zorder=3)
ax.text(47, -4.5, "bar flat on the bed\n(top face down)", ha="center", fontsize=9)
ax.text(2, 30, "trough arm", fontsize=9, rotation=63)
ax.set_xlim(-2, 58); ax.set_ylim(-8, 58); ax.set_aspect("equal")
ax.set_xlabel("mm"); ax.set_ylabel("height off the bed, mm")
ax.set_title("H11 as it prints (seen from the side): the arm's low end hangs 8 mm up")
fig.tight_layout(); fig.savefig(__import__("pathlib").Path(__file__).resolve().with_suffix(".png"))
print("ok")
