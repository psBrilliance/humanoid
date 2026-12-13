"""Preview sheets (PNG) so a part can be checked by eye before printing.

Each sheet: the part as printed (3D), its top view, the part seated on the
RS01 with the motor as a ghost, and a section through the motor axis (part in
blue, motor in red) -- the section is where tight fits and collisions show.
"""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import trimesh  # noqa: E402
from mpl_toolkits.mplot3d.art3d import Poly3DCollection  # noqa: E402

from humanoid_cad.part import Part  # noqa: E402

BLUE = np.array([0.25, 0.5, 0.85])
GREY = np.array([0.55, 0.55, 0.58])
LIGHT = np.array([0.35, -0.45, 0.82]) / np.linalg.norm([0.35, -0.45, 0.82])


def mesh(shape, tol: float = 0.1) -> trimesh.Trimesh:
  verts, tris = shape.tessellate(tol, 0.3)
  v = np.array([(p.x, p.y, p.z) for p in verts])
  return trimesh.Trimesh(v, np.array(tris), process=False)


def _draw(ax, m: trimesh.Trimesh, rgb, alpha: float = 1.0, elev: float = 30, azim: float = -60) -> None:
  """Shaded triangles; opaque meshes are back-face culled for the given view
  (matplotlib can't depth-sort, so hidden faces would otherwise draw on top)."""
  tris = m.vertices[m.faces]
  n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
  n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
  if alpha >= 1.0:
    e, a = np.radians(elev), np.radians(azim)
    view = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    keep = n @ view > 0
    tris, n = tris[keep], n[keep]
  shade = 0.35 + 0.65 * np.clip(n @ LIGHT, 0, 1)
  colours = np.clip(rgb[None, :] * shade[:, None], 0, 1)
  pc = Poly3DCollection(tris, facecolors=np.c_[colours, np.full(len(colours), alpha)], edgecolors="none")
  ax.add_collection3d(pc)


def _equal(ax, lo, hi) -> None:
  c = (lo + hi) / 2
  r = (hi - lo).max() / 2
  ax.set_xlim(c[0] - r, c[0] + r)
  ax.set_ylim(c[1] - r, c[1] + r)
  ax.set_zlim(c[2] - r, c[2] + r)
  ax.set_box_aspect((1, 1, 1))
  ax.set_xlabel("x")
  ax.set_ylabel("y")
  ax.set_zlabel("z")


def _section(ax, m: trimesh.Trimesh, colour: str, label: str) -> None:
  segs = trimesh.intersections.mesh_plane(m, plane_normal=[0, 1, 0], plane_origin=[0, 0, 0])
  for s in segs:
    ax.plot(s[:, 0], s[:, 2], color=colour, lw=0.8)
  ax.plot([], [], color=colour, label=label)


def render(part: Part, motor_mesh: trimesh.Trimesh | None, out_png) -> None:
  pm = mesh(part.print_solid)
  fig = plt.figure(figsize=(13, 10))
  fig.suptitle(f"{part.title}   [{part.material}, x{part.qty}]", fontsize=13)

  ax = fig.add_subplot(2, 2, 1, projection="3d")
  _draw(ax, pm, BLUE, elev=30, azim=-60)
  _equal(ax, pm.bounds[0], pm.bounds[1])
  ax.view_init(elev=30, azim=-60)
  ax.set_title("as printed (on the bed)")

  ax = fig.add_subplot(2, 2, 2, projection="3d")
  _draw(ax, pm, BLUE, elev=90, azim=-90)
  _equal(ax, pm.bounds[0], pm.bounds[1])
  ax.view_init(elev=90, azim=-90)
  ax.set_title("top view (bed side down)")

  if part.assembled is not None and motor_mesh is not None:
    am = mesh(part.assembled)
    ax = fig.add_subplot(2, 2, 3, projection="3d")
    _draw(ax, motor_mesh, GREY, alpha=0.12)
    _draw(ax, am, BLUE, elev=22, azim=-55)
    lo = np.minimum(am.bounds[0], motor_mesh.bounds[0])
    hi = np.maximum(am.bounds[1], motor_mesh.bounds[1])
    _equal(ax, lo, hi)
    ax.view_init(elev=22, azim=-55)
    ax.set_title("seated on the RS01 (motor = grey ghost)")

    ax = fig.add_subplot(2, 2, 4)
    _section(ax, motor_mesh, "tab:red", "RS01 (official model)")
    _section(ax, am, "tab:blue", "part")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x (mm)  [section through the motor axis, y = 0]")
    ax.set_ylabel("z (mm)  [+z = out of the output flange]")
    ax.legend(loc="lower left", fontsize=8)
    ax.set_title("section: look for gaps between blue and red")
  else:
    ax = fig.add_subplot(2, 2, 3, projection="3d")
    _draw(ax, pm, BLUE, elev=0, azim=-90)
    _equal(ax, pm.bounds[0], pm.bounds[1])
    ax.view_init(elev=0, azim=-90)
    ax.set_title("front view")
    ax = fig.add_subplot(2, 2, 4)
    ax.axis("off")
    ax.text(0.02, 0.95, part.notes, va="top", wrap=True, fontsize=10)

  fig.tight_layout()
  fig.savefig(out_png, dpi=110)
  plt.close(fig)
