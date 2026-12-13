"""How to move the ROLL (M06) by hand for hip-record (2026-12-12, the builder: "How do I turn M06?"). Seen as the builder
stands: facing the leg, the toe pointing at them, so the leg's outboard side (M02, the pitch motor) is on their RIGHT.
The roll swings the whole leg sideways about the roll axis (front to back, through M06 / H3 at the back and H4 at the
front): foot OUT = to the right (the M02 side), 30 deg to its stop; foot IN = to the left, 25 deg. Not a twist: that's
the yaw. Run from the repo root: ./cad/run python assembly/pictures/hip_roll_by_hand.py"""
import math
import pathlib

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from humanoid_cad.leg import hip as H

OUT = pathlib.Path(__file__).with_suffix(".png")
GREY = "#dcdcdc"
COL = {"H3": "#ff7f0e", "roll motor": "#1f77b4", "pitch motor": "#7f7f7f", "H1": "#98df8a", "H2": "#98df8a", "H4": "#f2b27a"}
LO, HI = np.array([-60.0, -190.0, -300.0]), np.array([70.0, 190.0, 160.0])
R_ARC = 270.0  # mm from the roll axis: the arrow drawn near the bottom of the thigh


def arc(ax, q_to: float, colour: str) -> None:
  """An arrow along the roll's swing, from hanging to q_to (deg, the CAD's sense: - = out), in the y-z plane."""
  th = np.radians(np.linspace(0.0, -q_to, 40))  # + th = toward +y (outboard, the viewer's right)
  y, z = R_ARC * np.sin(th), H.D - R_ARC * np.cos(th)
  x = np.full_like(y, 80.0)
  ax.plot(x, y, z, color=colour, lw=5, zorder=200)
  ax.scatter([x[-1]], [y[-1]], [z[-1]], s=220, color=colour, marker="o", zorder=201)


def panel(fig, rect, roll: float, title: str, colour: str | None) -> None:
  ax = fig.add_axes(rect, projection="3d")
  parts = H._visible(H.posed(roll=roll), thigh_full=True)
  orig = H._colour
  H._colour = lambda k: next((c for n, c in COL.items() if k == n or k.startswith(n + " ")), GREY)
  H._draw(ax, parts, 0, 0, LO, HI)
  H._colour = orig
  ax.set_box_aspect(tuple(HI - LO), zoom=1.3)
  if colour:
    arc(ax, roll, colour)
  for k, text, dy in (("roll motor", "M06\n(at the back)", -150.0), ("pitch motor", "M02", 120.0)):
    if k in parts:
      bb = parts[k].BoundingBox()
      cy, cz = (bb.ymin + bb.ymax) / 2, (bb.zmin + bb.zmax) / 2
      ax.plot([90, 90], [cy + 0.25 * dy, cy + 0.8 * dy], [cz, cz], color="black", lw=1.5, zorder=299)
      ax.text(90, cy + dy, cz, text, fontsize=15, weight="bold", ha="center", va="center", zorder=300,
              bbox=dict(fc="white", ec="black", alpha=0.9, pad=2.5))
  ax.set_title(title, fontsize=16, pad=0)


def main() -> None:
  fig = plt.figure(figsize=(24, 11))
  fig.suptitle("ROLL by hand (M06's page, \"Hip: move it by hand\"): as you stand, facing the leg with the toe toward you, "
               "M02 is on your RIGHT.\nHold the thigh near the knee and swing the WHOLE leg SIDEWAYS like a pendulum "
               "(don't twist it: that was the yaw). M06 (blue) turns H3 (orange) as it goes.\nFoot OUT = to YOUR RIGHT "
               "(the M02 side), about 30 deg, until it stops; foot IN = to YOUR LEFT, about 25 deg, until it stops. "
               "Hold each until it says \"got it\".", fontsize=15)
  panel(fig, (0.0, 0.0, 1 / 3, 0.83), 0.0, "1. hanging: hands off, start here", None)
  panel(fig, (1 / 3, 0.0, 1 / 3, 0.83), H.ROLL.q_min, "2. foot OUT: swing it to YOUR RIGHT (M02's side), hold", "#2ca02c")
  panel(fig, (2 / 3, 0.0, 1 / 3, 0.83), H.ROLL.q_max, "3. foot IN: swing it to YOUR LEFT, hold", "#d62728")
  fig.savefig(OUT, dpi=70)
  print(OUT)


if __name__ == "__main__":
  main()
