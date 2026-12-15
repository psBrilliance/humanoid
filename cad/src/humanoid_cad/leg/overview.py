"""Overall pictures of leg D with its hip (2026-12-09, the builder: "a few overall diagrams of the hips and one how it fits
together with the legs"). hip.render already draws the hip put together in colour from the front and from behind
(H_hip_assembly.png) and pulled apart (H_hip_exploded.png); this adds:

  H_hip_outline.png             the hip as flat outlines from the outboard side, the front and the inboard side, every
                                piece labelled with its part number
  L_leg_D_with_hip.png          the whole left leg (hip on the bench stub, thigh, shin, ankle, foot), coloured by section,
                                from the front-outboard, the outboard side and behind-inboard
  L_leg_D_with_hip_outline.png  the whole leg as flat outlines from the outboard side, the front and the inboard side,
                                every piece labelled

Drawn with a small painter's rasteriser (every triangle of every part sorted by depth, then drawn far to near), so parts
hide each other properly, which matplotlib's 3D axes can't do across parts.

  ./cad/run python -m humanoid_cad.leg.overview [out_dir]     (default: straight into prints/hip and prints/leg)
"""

from __future__ import annotations

import math
import sys
from functools import lru_cache
from pathlib import Path

import cadquery as cq
import numpy as np

from humanoid_cad.leg import concept, hip, thigh

MOTOR, DARK, STEEL, THIGH_C = "#8c8c8c", "#3c3c3c", "#c4c4c4", "#9ecae1"

SECTIONS = {  # section -> (colour, legend text)
  "pelvis": ("#6a51a3", "Bench pelvis stub: H8, H9, H10"),
  "yaw": ("tab:blue", "Yaw link: H5, H6, H7"),
  "roll": ("tab:orange", "Roll link: H1, H2, H3, H4, H11"),
  "thigh": (THIGH_C, "Thigh: T1, T2, T3, T4D"),
  "shin": ("tab:green", "Shin: D1, D2, D3, D4"),
  "crank": ("tab:red", "Ankle cranks: D15, D16"),
  "rod": ("goldenrod", "Push rods: D17, D18"),
  "knuckle": ("tab:brown", "Ankle knuckle: D5"),
  "foot": ("#17becf", "Foot: D6, D7, D8, D10"),
  "yoke": ("deeppink", "Swivel yokes: D11"),
  "motor": (MOTOR, "Motors (RS01)"),
  "steel": (STEEL, "Bearings, axles, bolts"),
  "dark": (DARK, "Plugs (XT30), TPU pads"),
}

CODES = {  # part key -> label on the outline pictures
  "H1": "H1", "H2": "H2", "H3": "H3", "H4": "H4", "H5": "H5", "H6": "H6", "H7": "H7", "H8": "H8", "H9": "H9",
  "H10+": "H10", "H10-": "H10", "H11": "H11", "6808": "6808 bearing",
  "yaw motor": "yaw motor", "roll motor": "roll motor", "pitch motor": "M02 hip pitch motor",
  "thigh outer": "T1", "thigh inner": "T2", "T3": "T3", "T4D": "T4D", "knee motor": "M03 knee motor",
  "shin outer": "D1", "shin mount": "D2", "shin inner": "D3", "shin ankle cheek": "D4",
  "HI motor": "M04 calf motor", "LO motor": "M05 lower ankle motor", "knuckle": "D5",
  "foot cheek (front)": "D6", "foot cheek (back)": "D7", "sole": "D8 sole", "pad": "D9 pads",
  "heel post (outboard)": "D10", "heel post (inboard)": "D10", "yoke (outboard)": "D11", "yoke (inboard)": "D11",
  "crank HI": "D15", "crank LO": "D16", "rod (outboard)": "D17 rod", "rod (inboard)": "D18 rod",
}
HIP_KEYS = ["H1", "H2", "H3", "H4", "H5", "H6", "H7", "H8", "H9", "H10+", "H10-", "H11", "6808",
            "yaw motor", "roll motor", "pitch motor", "thigh outer", "thigh inner"]


def section(k: str) -> str:
  if "xt30" in k or k == "pad":
    return "dark"
  if "motor" in k:
    return "motor"
  if k in ("H8", "H9", "H10+", "H10-"):
    return "pelvis"
  if k in ("H5", "H6", "H7"):
    return "yaw"
  if k in ("H1", "H2", "H3", "H4", "H11"):
    return "roll"
  if k.startswith("thigh") or k in ("T3", "T4D"):
    return "thigh"
  if k.startswith("shin"):
    return "shin"
  if k.startswith("crank"):
    return "crank"
  if k.startswith("rod (") or k in ("rod (outboard)", "rod (inboard)"):
    return "rod"
  if k == "knuckle":
    return "knuckle"
  if k.startswith(("foot cheek", "sole", "heel post")):
    return "foot"
  if k.startswith("yoke"):
    return "yoke"
  return "steel"


@lru_cache(maxsize=None)
def whole_leg() -> dict[str, cq.Shape]:
  """Every part of leg D with the hip, in the hip's frame L (x forward, y outboard, z up, origin on the hip pitch axis),
  neutral pose (standing straight, foot level). The hip and the thigh's upper half from hip.posed(); the knee end of the
  thigh as leg D has it (T3, T4D with its 100 deg knee stop) and everything below from concept.leg() / assembly_d."""
  from humanoid_cad.leg import assembly_d

  down = cq.Vector(0, -thigh.THIGH, 0)  # the knee frame F has the hip at y = +THIGH; the hip's pitch frame has it at 0

  def to_l(s: cq.Shape) -> cq.Shape:
    return hip.from_pitch(s.translate(down))

  out = {k: s for k, s in hip.posed().items() if not k.startswith(("thigh knee", "knee motor"))}
  sc = assembly_d.scene()
  out["T3"], out["T4D"] = to_l(sc["T3"]), to_l(sc["T4D"])
  out["knee motor"] = to_l(sc["M03"])
  for k, (s, _, _) in concept.leg().items():
    if k.startswith(("thigh", "knee motor", "hip motor")):
      continue
    out[f"ankle {k}" if k in ("pitch axle", "roll axle") else k] = to_l(s)
  return out


# --- the rasteriser ---------------------------------------------------------------------------------------------------
def _basis(d) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  d = np.asarray(d, float)
  d /= np.linalg.norm(d)
  right = np.cross([0.0, 0.0, 1.0], d)
  right /= np.linalg.norm(right)
  return right, np.cross(d, right), d


def view_dir(elev: float, azim: float) -> np.ndarray:
  """matplotlib's convention: the viewer sits at this direction from the middle."""
  e, a = math.radians(elev), math.radians(azim)
  return np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])


_MESHES: dict[tuple, object] = {}


def _mesh(key: str, shape: cq.Shape, tol: float, max_edge: float | None = None):
  from humanoid_cad import preview

  k = (key, id(shape), tol, max_edge)
  if k not in _MESHES:
    m = preview.mesh(shape, tol)
    if max_edge:  # big flat triangles sort wrongly in the painter's algorithm below: cut them small
      import trimesh

      v, f = trimesh.remesh.subdivide_to_size(m.vertices, m.faces, max_edge)
      m = trimesh.Trimesh(v, f, process=False)
    _MESHES[k] = m
  return _MESHES[k]


def raster(parts: dict[str, cq.Shape], colours: dict[str, str], d, px: float, shaded: bool, tol: float = 0.4, ss: int = 2,
           max_edge: float | None = None):
  """Orthographic picture along d (toward the viewer). Returns (rgb image, id image (index into keys, -1 = nothing),
  keys, extent (u0, u1, w0, w1) in mm, mm per pixel of the returned images). max_edge (mm): split bigger triangles
  first, for parts whose big flat faces sit close over others (the rover's decks)."""
  import matplotlib.colors as mc
  from PIL import Image, ImageDraw

  right, up, d = _basis(d)
  keys = list(parts)
  uv, dep, nrm, ids = [], [], [], []
  for i, k in enumerate(keys):
    m = _mesh(k, parts[k], tol, max_edge)
    t = m.vertices[m.faces]
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    keep = n @ d > 1e-6  # facing the viewer
    t, n = t[keep], n[keep]
    uv.append(np.stack([t @ right, t @ up], axis=-1))
    dep.append((t @ d).mean(axis=1))
    nrm.append(n)
    ids.append(np.full(len(t), i))
  uv, dep, nrm, ids = np.concatenate(uv), np.concatenate(dep), np.concatenate(nrm), np.concatenate(ids)
  pad = 4.0
  u0, w0 = uv[..., 0].min() - pad, uv[..., 1].min() - pad
  u1, w1 = uv[..., 0].max() + pad, uv[..., 1].max() + pad
  p = px / ss
  W, H = int(math.ceil((u1 - u0) / p)), int(math.ceil((w1 - w0) / p))
  pix = np.stack([(uv[..., 0] - u0) / p, (w1 - uv[..., 1]) / p], axis=-1)
  base = np.array([mc.to_rgb(colours[k]) for k in keys])
  if shaded:
    light = 0.55 * np.array([0.3, -0.5, 0.8]) / np.linalg.norm([0.3, -0.5, 0.8]) + 0.45 * d
    light /= np.linalg.norm(light)
    shade = 0.42 + 0.58 * np.clip(nrm @ light, 0, 1)
  else:
    shade = np.ones(len(nrm))
  col = np.clip(base[ids] * shade[:, None], 0, 1)
  col8 = (col * 255).astype(np.uint8)
  img = Image.new("RGB", (W, H), (255, 255, 255))
  idm = Image.new("I", (W, H), 0)
  di, dr = ImageDraw.Draw(idm), ImageDraw.Draw(img)
  for j in np.argsort(dep):  # far to near
    pts = [tuple(q) for q in pix[j]]
    di.polygon(pts, fill=int(ids[j]) + 1)
    dr.polygon(pts, fill=tuple(int(c) for c in col8[j]))
  idn = np.asarray(idm, dtype=np.int64) - 1
  rgb = np.asarray(img).copy()
  edge = np.zeros(idn.shape, bool)
  edge[:, :-1] |= idn[:, :-1] != idn[:, 1:]
  edge[:-1, :] |= idn[:-1, :] != idn[1:, :]
  for _ in range(ss - 1):  # keep the outlines ~1 output pixel wide
    e2 = edge.copy()
    e2[1:] |= edge[:-1]; e2[:, 1:] |= edge[:, :-1]
    edge = e2
  rgb[edge] = (35, 35, 35)
  out = Image.fromarray(rgb).resize((W // ss, H // ss), Image.LANCZOS)
  idn_small = idn[::ss, ::ss][: H // ss, : W // ss]
  return np.asarray(out), idn_small, keys, (u0, u0 + (W // ss) * px, w1 - (H // ss) * px, w1), px


def _anchors(idn, keys, extent, px, wanted, min_px: int = 30) -> dict[str, tuple[float, float]]:
  """key -> a visible point (mm) on that part near the middle of what can be seen of it."""
  out = {}
  u0, _, _, w1 = extent
  for k in wanted:
    if k not in keys:
      continue
    r, c = np.nonzero(idn == keys.index(k))
    if len(r) < min_px:
      continue
    j = np.argmin((r - r.mean()) ** 2 + (c - c.mean()) ** 2)
    out[k] = (u0 + (c[j] + 0.5) * px, w1 - (r[j] + 0.5) * px)
  return out


def _place_labels(ax, anchors: dict, texts: dict, colours: dict, extent, gap: float, step: float, fs: float) -> list:
  """Labels in a column on each side (gap mm out from the drawing, at least step mm apart), leader lines to their
  anchors. Returns what it drew (so it can be redrawn at a new scale)."""
  u0, u1, w0, w1 = extent
  mid = (u0 + u1) / 2
  made = []
  for side, x in ((-1, u0 - gap), (1, u1 + gap)):
    items = sorted(((k, a) for k, a in anchors.items() if (a[0] >= mid) == (side > 0)), key=lambda t: -t[1][1])
    ys, last = [], None
    for _, (_, w) in items:
      y = min(w, w1) if last is None else min(w, last - step)
      ys.append(y)
      last = y
    if ys and ys[-1] < w0:  # ran off the bottom: shift the column up
      ys = [y + (w0 - ys[-1]) for y in ys]
    for (k, (au, aw)), y in zip(items, ys):
      c = colours[k]
      made.append(ax.annotate(texts[k], xy=(au, aw), xytext=(x, y), fontsize=fs, fontweight="bold",
                              color="#333333" if c in (MOTOR, STEEL, THIGH_C, DARK) else c,
                              ha="right" if side < 0 else "left", va="center", zorder=30,
                              bbox=dict(fc="white", ec=c, lw=1.0, alpha=0.95),
                              arrowprops=dict(arrowstyle="-", color="black", lw=0.9, shrinkA=0, shrinkB=0)))
      made += ax.plot([au], [aw], "o", ms=3.2, color="black", zorder=31)
  return made


def _layout(fig, panels, fs: float, gap_pt: float = 26.0, rounds: int = 5) -> None:
  """Place each panel's labels at the panel's real scale, then widen its limits so they fit inside it (equal aspect:
  the panel zooms out, so the scale changes: repeat). Labels never run into the next panel or crowd each other."""
  from matplotlib.text import Annotation, Text

  for _ in range(rounds):
    fig.canvas.draw()
    for pnl in panels:
      ax, anchors, texts, colours, ext = pnl["ax"], pnl["anchors"], pnl["texts"], pnl["colours"], pnl["ext"]
      mm_pt = (ax.get_xlim()[1] - ax.get_xlim()[0]) / ax.get_window_extent().width * fig.dpi / 72.0
      for a in pnl["drawn"]:
        a.remove()
      pnl["drawn"] = _place_labels(ax, anchors, texts, colours, ext, gap_pt * mm_pt, fs * 1.9 * mm_pt, fs)
    fig.canvas.draw()
    r = fig.canvas.get_renderer()
    for pnl in panels:
      ax, ext = pnl["ax"], pnl["ext"]
      inv = ax.transData.inverted()
      xs, ys = [ext[0], ext[1]], [ext[2], ext[3]]
      for a in pnl["drawn"]:
        if isinstance(a, Annotation):
          bb = Text.get_window_extent(a, r).expanded(1.12, 1.5)
          (x0, y0), (x1, y1) = inv.transform([[bb.x0, bb.y0], [bb.x1, bb.y1]])
          xs += [x0, x1]
          ys += [y0, y1]
      ax.set_xlim(min(xs) - 2, max(xs) + 2)
      ax.set_ylim(min(ys) - 2, max(ys) + 14)


OUTLINE_VIEWS = (((0.0, 1.0, 0.0), "from the OUTBOARD side (front to the LEFT)", "<- FRONT"),
                 ((1.0, 0.0, 0.0), "from the FRONT (outboard to the RIGHT)", None),
                 ((0.0, -1.0, 0.0), "from the INBOARD side (front to the RIGHT)", "FRONT ->"))


def _outline_figure(parts, colours, texts, title, out_png, px, gap, figsize, fs, legend=None) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  fig, axes = plt.subplots(1, 3, figsize=figsize, gridspec_kw=dict(wspace=0.02))
  fig.suptitle(title, fontsize=15)
  panels = []
  for ax, (d, sub, arrow) in zip(axes, OUTLINE_VIEWS):
    rgb, idn, keys, ext, p = raster(parts, colours, d, px, shaded=False)
    ax.imshow(rgb, extent=ext, interpolation="lanczos", zorder=1)
    anchors = _anchors(idn, keys, ext, p, [k for k in texts if k in parts])
    # one label per text (H10 / D10 / D11 come in pairs): keep the one nearer the middle of the view
    best: dict[str, str] = {}
    for k, a in anchors.items():
      t = texts[k]
      if t not in best or abs(a[0] - (ext[0] + ext[1]) / 2) < abs(anchors[best[t]][0] - (ext[0] + ext[1]) / 2):
        best[t] = k
    anchors = {k: anchors[k] for k in best.values()}
    ax.set_xlim(ext[0] - gap * 3, ext[1] + gap * 3)
    ax.set_ylim(ext[2] - 6, ext[3] + 14)
    if arrow:
      ax.text(ext[0] if arrow.startswith("<") else ext[1], ext[3] + 8, arrow, fontsize=13, fontweight="bold",
              ha="left" if arrow.startswith("<") else "right")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(sub, fontsize=12.5)
    panels.append(dict(ax=ax, anchors=anchors, texts=texts, colours=colours, ext=ext, drawn=[]))
  _layout(fig, panels, fs)
  if legend:
    from matplotlib.patches import Patch

    fig.legend(handles=[Patch(color=c, label=t) for c, t in legend], loc="lower center", ncol=min(len(legend), 5),
               fontsize=11.5, frameon=False)
  fig.savefig(out_png, dpi=80, bbox_inches="tight")
  plt.close(fig)


def _hip_colour(k: str) -> str:
  return hip._colour(k)


def render_hip_outline(out_png) -> None:
  parts = {k: s for k, s in hip.posed().items() if not k.startswith(("thigh knee", "knee motor"))}
  colours = {k: _hip_colour(k) for k in parts}
  texts = {k: CODES[k] for k in HIP_KEYS}
  _outline_figure(parts, colours, texts,
                  "Leg D hip (left leg) as outlines, standing straight: yaw motor on top (output down), roll motor behind "
                  "(output forward), pitch motor outboard.\nPale blue = the thigh's top (T1/T2, already printed). Grey = motors.",
                  out_png, px=0.3, gap=22.0, figsize=(27, 12.5), fs=11)


def render_leg_outline(out_png) -> None:
  parts = whole_leg()
  colours = {k: SECTIONS[section(k)][0] for k in parts}
  texts = dict(CODES)
  legend = [SECTIONS[s] for s in SECTIONS if s not in ("dark",)]
  _outline_figure(parts, colours, texts,
                  "Leg D (left) with its hip, standing straight, foot level: every piece by part number", out_png,
                  px=0.45, gap=40.0, figsize=(30, 22), fs=11.5, legend=legend)


def render_leg(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt
  from matplotlib.patches import Patch

  parts = whole_leg()
  colours = {k: SECTIONS[section(k)][0] for k in parts}
  views = ((view_dir(14, 35), "from the front, outboard side"), (view_dir(8, 90), "from the outboard side, front to the LEFT"),
           (view_dir(14, -145), "from behind, inboard side"))
  fig, axes = plt.subplots(1, 3, figsize=(24, 17), gridspec_kw=dict(wspace=0.0))
  fig.suptitle("Leg D (left) with its hip on the bench pelvis stub, standing straight, coloured by section", fontsize=16)
  for ax, (d, title) in zip(axes, views):
    rgb, _, _, ext, _ = raster(parts, colours, d, 0.4, shaded=True)
    ax.imshow(rgb, extent=ext, interpolation="lanczos")
    ax.set_aspect("equal")
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)
  fig.legend(handles=[Patch(color=c, label=t) for c, t in SECTIONS.values()], loc="lower center", ncol=5, fontsize=13,
             frameon=False)
  fig.savefig(out_png, dpi=80, bbox_inches="tight")
  plt.close(fig)


def render_all(out_dir) -> None:
  out_dir = Path(out_dir)
  out_dir.mkdir(parents=True, exist_ok=True)
  render_hip_outline(out_dir / "H_hip_outline.png")
  render_leg(out_dir / "L_leg_D_with_hip.png")
  render_leg_outline(out_dir / "L_leg_D_with_hip_outline.png")


if __name__ == "__main__":
  if len(sys.argv) > 1:
    render_all(sys.argv[1])
  else:  # straight into prints/ (hip/ and leg/)
    import tempfile

    from humanoid_cad import folders

    with tempfile.TemporaryDirectory() as tmp:
      render_all(tmp)
      print("\n".join(folders.place(tmp)))
