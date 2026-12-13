"""How the roll motor (M06) turns the leg: through H3 (2026-12-12, the builder: "H3 doesn't seem to connect to anything").
M06's output turns H3; H1 (outboard) and H2 (inboard) are screwed into H3's side inserts at the back and H4's at the
front, so the whole roll link (H1 + H2 + H3 + H4 + H11, with M02 and the thigh) turns with M06. Without the screws into
H3 the leg just pivots on H4's bearing and M06 turns H3 by itself. Seen as from the front of the bench: outboard, the
front of the leg to the LEFT. Run from the repo root: ./cad/run python assembly/pictures/H3_roll_drive.py"""
import pathlib

import cadquery as cq
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from humanoid_cad.leg import hip as H

OUT = pathlib.Path(__file__).with_suffix(".png")
GREY = "#dcdcdc"
COL = {"H3": "#ff7f0e", "H4": "#f2b27a", "H1": "#2ca02c", "H2": "#2ca02c", "roll motor": "#1f77b4", "H11": "#98df8a"}
VIEW = (22, 72)  # from outboard, a little from the front and above: the front of the leg to the left


def centre(s: cq.Shape):
  bb = s.BoundingBox()
  return ((bb.xmin + bb.xmax) / 2, (bb.ymin + bb.ymax) / 2, (bb.zmin + bb.zmax) / 2)


def panel(fig, rect, parts: dict, title: str, labels: dict) -> None:
  ax = fig.add_axes(rect, projection="3d")
  orig = H._colour
  H._colour = lambda k: COL.get(k, COL.get(k.split(" M3")[0], GREY)) if not k.startswith("pitch motor") else "#9a9a9a"
  lo, hi = H._bounds(parts)
  H._draw(ax, parts, *VIEW, lo, hi)
  H._colour = orig
  ax.set_box_aspect(tuple(hi - lo), zoom=1.25)
  for k, (text, off) in labels.items():
    if k in parts:
      x, y, z = centre(parts[k])
      ax.text(x + off[0], y + off[1], z + off[2], text, fontsize=13, weight="bold", ha="center", zorder=100,
              bbox=dict(fc="white", ec="none", alpha=0.75, pad=1.5))
  ax.set_title(title, fontsize=14, pad=0)


def main() -> None:
  base = H._visible(H.posed())
  cut = cq.Solid.makeBox(400, 400, 400, cq.Vector(-200, -200, -95))  # only the top of the thigh
  base = {k: (s.intersect(cut) if k.startswith("thigh") else s) for k, s in base.items()}
  fig = plt.figure(figsize=(22, 11))
  fig.suptitle("How the ROLL motor (M06, blue) moves the leg: its output turns H3 (orange). H1 and H2 (green, the "
               "roll link's side plates) are SCREWED INTO H3's sides\n(2 x M4x16 each, into H3's brass inserts) at the back, "
               "and into H4 at the front (on the roll axle's bearing). So M06 -> H3 -> H1 + H2 -> M02 + the thigh: the "
               "whole leg rolls sideways.\nWithout the screws into H3, the leg just pivots on H4 and M06 turns H3 on its own. "
               "Seen from the front of the bench (outboard): the leg's front to your LEFT.", fontsize=14)
  no_h1 = {k: s for k, s in base.items() if not (k == "H1" or k.startswith(("pitch motor", "pitch M3", "H11")))}
  panel(fig, (0.0, 0.0, 0.5, 0.86), no_h1, "H1 + M02 lifted off to show H3 on M06's output",
        {"H3": ("H3", (0, 30, 0)), "roll motor": ("M06\n(roll motor)", (-10, 0, 45)), "H4": ("H4", (0, 30, 0)),
         "H2": ("H2 (inboard)", (0, 0, -45))})
  apart = {}
  for k, s in base.items():
    dy = 70 if (k == "H1" or k.startswith(("pitch motor", "pitch M3", "H11", "thigh outer"))) else \
        -70 if (k == "H2" or k.startswith(("pitch axle", "thigh inner"))) else 0
    apart[k] = s.translate(cq.Vector(0, dy, 0)) if dy else s
  panel(fig, (0.5, 0.0, 0.5, 0.86), apart, "Pulled apart sideways: H1's back corner screws into H3's outboard side, "
        "H2's into its inboard side",
        {"H3": ("H3", (0, 30, 10)), "H1": ("H1 (outboard)", (0, 15, 40)), "roll motor": ("M06", (-10, 0, 45)),
         "H4": ("H4", (0, 25, -15))})
  fig.savefig(OUT, dpi=72)
  print(OUT)


if __name__ == "__main__":
  main()
