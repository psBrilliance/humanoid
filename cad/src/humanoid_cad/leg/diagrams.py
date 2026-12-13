"""Explanatory pictures for the leg stage, made by every build (the build clears old PNGs):
  L4_insert_map.png        where the knee's 4 M4 inserts go (L4b, L4c)
  F1_on_knee.png           the fan shroud on the knee test, 3D views + a section
  L4e_bolt_section.png     the printed bolt and both nuts, cut through the axis
"""

from __future__ import annotations

import cadquery as cq
import numpy as np

from humanoid_cad import rs01
from humanoid_cad.leg import fan_shroud as fs
from humanoid_cad.leg import knee_test as k
from humanoid_cad.leg import printed_bolt as pb


def _plt():
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  return plt


def _tris(shape: cq.Shape, tol: float = 0.3):
  v, t = shape.tessellate(tol, 0.4)
  return np.array([(p.x, p.y, p.z) for p in v]), np.array(t)


def _shade(v, t, base):
  n = np.cross(v[t[:, 1]] - v[t[:, 0]], v[t[:, 2]] - v[t[:, 0]])
  n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
  light = np.array([0.4, -0.5, 0.75])
  light /= np.linalg.norm(light)
  i = 0.45 + 0.55 * np.clip(np.abs(n @ light), 0, 1)
  return np.clip(np.outer(i, base), 0, 1)


# --- inserts ------------------------------------------------------------------------------
def insert_map(out_png) -> None:
  plt = _plt()
  from mpl_toolkits.mplot3d.art3d import Poly3DCollection

  def draw(ax, shape, base, holes, others, elev, azim, title):
    v, t = _tris(shape)
    ax.computed_zorder = False
    ax.add_collection3d(Poly3DCollection(v[t], facecolors=_shade(v, t, np.array(base)), edgecolor="none"))
    lo, hi = v.min(0), v.max(0)
    mid, span = (lo + hi) / 2, (hi - lo).max() / 2 * 0.85
    ax.set_xlim(mid[0] - span, mid[0] + span)
    ax.set_ylim(mid[1] - span, mid[1] + span)
    ax.set_zlim(mid[2] - span, mid[2] + span)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev, azim)
    ax.set_axis_off()
    for x, y, z in others:
      ax.scatter([x], [y], [z + 0.3], s=160, facecolors="white", edgecolors="#888888", linewidths=1.2, depthshade=False, zorder=10)
    for (x, y, z), n in holes:
      ax.scatter([x], [y], [z + 0.3], s=520, c="#d62728", edgecolors="black", linewidths=1.5, depthshade=False, zorder=11)
      ax.text(x, y, z + 0.3, str(n), color="white", fontsize=12, fontweight="bold", ha="center", va="center", zorder=12)
    ax.set_title(title, fontsize=10.5, pad=2)

  fig = plt.figure(figsize=(15, 8.2))
  fig.suptitle("Knee test: 4 x M4 heat-set inserts (8 mm), red 1-4. Press each one in flush. "
               "Every other hole gets a screw, not an insert.", fontsize=12, fontweight="bold")
  # L4b as printed (column up): rotate the F-frame part 180 deg about X
  b = k.thigh_inner_f().rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)
  bb = b.BoundingBox()
  draw(fig.add_subplot(1, 2, 1, projection="3d"), b, (0.35, 0.55, 0.85),
       holes=[((x, -y, bb.zmax), i + 1) for i, (x, y) in enumerate(k.JOINT)],
       others=[(0.0, 0.0, bb.zmin + (k.TI_Z[1] - k.TI_Z[0]))],
       elev=16, azim=-40,
       title="L4b  thigh INNER plate (blue)\nas it came off the printer: round plate flat on the bed, tall column standing up.\n"
             "1 + 2: in the TOP of the column. L4a's 2 screws go into them later.")
  # L4c in F: its flat inboard face is up (the side that was on the bed), bosses underneath
  c = k.shin_outer_f()
  zf = c.BoundingBox().zmax
  draw(fig.add_subplot(1, 2, 2, projection="3d"), c, (0.95, 0.6, 0.25),
       holes=[((x, y, zf), i + 3) for i, (x, y) in enumerate(k.BRIDGE_HOLES)],
       others=[(*rs01.polar(rs01.OUTPUT_BOLT_D / 2, a + k.SPIN), zf) for a in rs01.OUTPUT_M4_ANGLES],
       elev=40, azim=-58,
       title="L4c  shin OUTER plate (orange)\nturned over: the FLAT side up (the side that was on the bed), round bosses underneath.\n"
             "3 + 4: at the narrow end, away from the round hub. L4d's 2 screws go into them later.")
  fig.text(0.25, 0.06, "White circle = the axle hole (the shoulder bolt / printed bolt goes through it).",
           ha="center", fontsize=10, color="#555555")
  fig.text(0.75, 0.06, "White circles round the hub = the 6 motor-output screw holes (no inserts).",
           ha="center", fontsize=10, color="#555555")
  fig.text(0.5, 0.015, "L4a (thigh outer, holds the motor) and L4d (shin inner, holds the bearing) get NO inserts: "
           "their holes are for screws.", ha="center", fontsize=10.5)
  fig.subplots_adjust(left=0.01, right=0.99, top=0.86, bottom=0.08, wspace=0.02)
  fig.savefig(out_png, dpi=110)
  plt.close(fig)


# --- fan shroud on the knee ---------------------------------------------------------------
def shroud_on_knee(out_png, q: float = 30.0, fan_t: float = 20.0) -> None:
  plt = _plt()
  from mpl_toolkits.mplot3d.art3d import Poly3DCollection

  fan = cq.Solid.makeBox(40, 40, fan_t, cq.Vector(-20, -20, fs.PLATE_Z[0] - fan_t)).cut(
    cq.Solid.makeCylinder(19, fan_t + 2, cq.Vector(0, 0, fs.PLATE_Z[0] - fan_t - 1)))
  static, moving = k.scene()
  items = [
    ("motor", k._rot(rs01.load(), k.SPIN), "#d62728", 0.25),
    ("thigh outer", static["thigh outer"], "#1f77b4", 0.55),
    ("thigh inner", static["thigh inner"], "#1f77b4", 0.55),
    ("shin outer", k.shin_pose(moving["shin outer"], q), "#ff7f0e", 0.6),
    ("shin inner", k.shin_pose(moving["shin inner"], q), "#ff7f0e", 0.6),
    ("shroud", k._rot(fs.shroud_body(), k.SPIN), "#2ca02c", 0.85),
    ("fan", k._rot(fan, k.SPIN), "#555555", 0.9),
  ]
  meshes = [(n, *_tris(k.to_world(s), 0.4), c, a) for n, s, c, a in items]
  fig = plt.figure(figsize=(15, 7.5))
  fig.suptitle("F1 fan shroud on the knee test (left knee). Green = shroud, grey = 40 mm fan, red = motor, "
               "blue = thigh, orange = shin.\nAir: the fan blows onto the motor's back cap, then runs forward along the "
               "housing inside the skirt and leaves in front of the skirt (arrows).", fontsize=10)
  allv = np.vstack([m[1] for m in meshes])
  lo, hi = allv.min(0), allv.max(0)
  mid, span = (lo + hi) / 2, (hi - lo).max() / 2
  for i, (elev, azim, title) in enumerate(((15, -60, "from the front-outside"), (10, 20, "from behind-outside"))):
    ax = fig.add_subplot(1, 3, i + 1, projection="3d")
    for _, v, t, c, a in meshes:
      ax.add_collection3d(Poly3DCollection(v[t], facecolor=c, edgecolor="none", alpha=a))
    ax.set_xlim(mid[0] - span, mid[0] + span)
    ax.set_ylim(mid[1] - span, mid[1] + span)
    ax.set_zlim(mid[2] - span, mid[2] + span)
    ax.view_init(elev, azim)
    ax.set_title(title, fontsize=9)
    ax.set_xlabel("forward")
    ax.set_ylabel("outboard")
    ax.set_zlabel("up")
  # section through the motor axis (world x = 0 plane), looking forward
  ax = fig.add_subplot(1, 3, 3)
  for _, s, c, _ in items:
    sec = k.to_world(s).intersect(cq.Solid.makeBox(0.6, 400, 400, cq.Vector(-0.3, -200, -200)))
    for f in sec.Faces():
      if abs(f.normalAt().x) > 0.99:
        outer = f.outerWire()
        for w in [outer, *f.innerWires()]:
          pts = np.array([(p.y, p.z) for p in (w.positionAt(t) for t in np.linspace(0, 1, 200))])
          if w is outer:
            ax.fill(pts[:, 0], pts[:, 1], color=c, alpha=0.5, lw=0)
          ax.plot(pts[:, 0], pts[:, 1], color=c, lw=0.8)
  ax.annotate("", xy=(68, 0), xytext=(92, 0), arrowprops=dict(arrowstyle="->", color="k", lw=1.5))
  for sgn in (1, -1):
    ax.annotate("", xy=(30, sgn * 47), xytext=(52, sgn * 44), arrowprops=dict(arrowstyle="->", color="k", lw=1.2))
  ax.set_aspect("equal")
  ax.set_title("section through the motor axis (outboard to the right)", fontsize=9)
  ax.set_xlabel("outboard (mm from the knee's middle)")
  ax.set_ylabel("up (mm)")
  ax.set_xlim(-40, 100)
  ax.set_ylim(-70, 70)
  fig.tight_layout()
  fig.savefig(out_png, dpi=110)
  plt.close(fig)


# --- printed bolt + nuts ------------------------------------------------------------------
def axis_cut(shape: cq.Shape, xs: np.ndarray, zs: np.ndarray, stl_path) -> np.ndarray:
  """Occupancy grid (z, x) of `shape` cut by the plane y = 0, from its exported mesh
  (even-odd scanlines), so it doesn't trust OCC's booleans."""
  import trimesh

  cq.exporters.export(shape, str(stl_path), tolerance=0.005, angularTolerance=0.03)
  m = trimesh.load(stl_path)
  segs = trimesh.intersections.mesh_plane(m, plane_normal=[0, 1, 0], plane_origin=[0, 0, 0])
  xa, za, xb, zb = segs[:, 0, 0], segs[:, 0, 2], segs[:, 1, 0], segs[:, 1, 2]
  grid = np.zeros((len(zs), len(xs)), bool)
  for i, z in enumerate(zs):
    hit = (np.minimum(za, zb) <= z) & (np.maximum(za, zb) > z)
    t = (z - za[hit]) / (zb[hit] - za[hit])
    xc = np.sort(xa[hit] + t * (xb[hit] - xa[hit]))
    for a, b in zip(xc[0::2], xc[1::2]):
      grid[i] |= (xs >= a) & (xs < b)
  return grid


def bolt_section(out_png) -> None:
  import tempfile
  from pathlib import Path

  plt = _plt()
  dx = 0.01
  xs = np.arange(-7, 7, dx) + dx / 2
  zs = np.arange(0, 34, dx) + dx / 2
  ext = (xs[0], xs[-1], zs[0], zs[-1])
  z_th = pb.HEAD_H + k.SHOULDER_L
  with tempfile.TemporaryDirectory() as d:
    tmp = Path(d) / "cut.stl"
    gb = axis_cut(pb.bolt_body(), xs, zs, tmp)
    fig, axs = plt.subplots(1, 3, figsize=(13, 6.5))
    axs[0].imshow(gb, origin="lower", extent=ext, cmap="Greys", vmin=0, vmax=2)
    axs[0].set_title("printed bolt, cut in half\n(as printed: head on the bed)", fontsize=9)
    for ax, (name, c) in zip(axs[1:], pb.NUT_CLEAR.items()):
      gn = axis_cut(pb.nut_body(c, mark=name == "loose").translate(cq.Vector(0, 0, z_th + 3.5)), xs, zs, tmp)
      img = np.ones(gb.shape + (3,))
      img[gb] = (0.6, 0.6, 0.6)
      img[gn] = (0.17, 0.63, 0.17)
      ax.imshow(img, origin="lower", extent=ext)
      ax.set_xlim(-6.5, 6.5)
      ax.set_ylim(z_th + 1.5, z_th + 9.5)
      ax.set_title(f"{name} nut (thread +{c:.2f} mm) on the bolt, zoomed\ngrey = bolt, green = nut, white = air"
                   + ("\n(the flat corner on the right marks the loose one)" if name == "loose" else ""), fontsize=9)
    for ax in axs:
      ax.set_xlabel("mm")
    fig.suptitle("L4e printed shoulder bolt (8 mm shoulder, M6 x 1 thread) and the two L4f nuts", fontsize=11)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def render_all(out_dir) -> None:
  insert_map(out_dir / "L4_insert_map.png")
  shroud_on_knee(out_dir / "F1_on_knee.png")
  bolt_section(out_dir / "L4e_bolt_section.png")
