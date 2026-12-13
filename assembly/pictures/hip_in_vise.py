"""Leg D + hip in the vise by H8's post, seen from the outboard side: the vise grips the post's side faces, so the
vise and bench are IN FRONT of the leg, where the hip pitch test swings it (80 deg forward). Numbers from the CAD
(hip.py / overview.whole_leg: post top 150.5 above the pitch axis, sole 483 below, reach 491 from the pitch axis).
The vise and bench are drawn at a typical size (jaw top ~150 mm above the bench): the builder's real vise decides.
Run: python3 assembly/pictures/hip_in_vise.py"""
import math
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle, Wedge

OUT = pathlib.Path(__file__).with_suffix(".png")
REACH, BACK, FWD = 491.0, 40.0, 80.0


def leg(ax, q: float, **kw) -> None:
  """Leg D as blocks, turned q deg forward about the pitch axis (x forward = drawn to the RIGHT here... flipped below)."""
  c, s = math.cos(math.radians(q)), math.sin(math.radians(q))

  def tf(x, z):  # forward = +x; turning forward lifts the leg toward +x
    return (x * c - z * s, x * s + z * c)

  thigh = [(-22, 20), (22, 20), (22, -210), (-22, -210)]
  shin = [(-20, -210), (20, -210), (20, -440), (-20, -440)]
  foot = [(-60, -455), (100, -455), (100, -483), (-60, -483)]
  for poly in (thigh, shin, foot):
    ax.add_patch(Polygon([tf(*p) for p in poly], closed=True, **kw))
  ax.add_patch(Circle(tf(0, -210), 39, **kw))


def main() -> None:
  fig, ax = plt.subplots(figsize=(13, 10))
  # clear zone the pitch test needs: the leg's sweep from 40 back to 80 forward
  ax.add_patch(Wedge((0, 0), REACH + 20, -90 - BACK, -90 + FWD, fc="#e8f4e8", ec="none"))
  for q, a in ((FWD, 0.35), (-BACK, 0.35)):
    leg(ax, q, fc="#2ca02c", alpha=a, ec="none")
  leg(ax, 0, fc="#2ca02c", ec="none")
  # the hip (side view, roughly): stub + yaw motor on top, roll motor behind, pitch motor at the axis
  ax.add_patch(Rectangle((-46, 102.5), 132, 48, fc="#6a51a3"))  # H8 + post
  ax.add_patch(Rectangle((-39, 103), 78, 40, fc="#777777"))  # yaw motor
  ax.add_patch(Rectangle((-63, 67), 107, 36, fc="#1f77b4"))  # H5/H9
  ax.add_patch(Rectangle((-86, 0), 40, 80, fc="#777777"))  # roll motor (behind)
  ax.add_patch(Circle((0, 0), 46, fc="#ff7f0e"))  # roll link / pitch motor
  # vise + bench (typical sizes)
  ax.add_patch(Rectangle((42, 125), 130, 28, fc="#555555"))
  ax.text(107, 139, "vise jaws", color="white", ha="center", va="center", fontsize=10)
  ax.add_patch(Rectangle((80, 0), 92, 125, fc="#bbbbbb"))
  ax.text(126, 62, "vise\nbody", ha="center", va="center", fontsize=11)
  ax.add_patch(Rectangle((80, -40), 600, 40, fc="#8b5a2b"))
  ax.text(400, -20, "bench top", color="white", ha="center", va="center", fontsize=11)
  ax.plot([80, 80], [-40, -560], color="#8b5a2b", ls="--", lw=1)
  ax.text(88, -540, "bench edge", color="#8b5a2b", rotation=90, fontsize=10)
  # where the leg meets the bench edge going forward
  hit = math.degrees(math.atan2(80, 40) - math.asin(22 / math.hypot(80, 40)))  # thigh front face (x 22) meets the corner
  ax.annotate(f"thigh meets the bench edge\nat about {hit - 0:.0f} deg forward\n(the stop is at 80)", xy=(80, -40),
              xytext=(230, -230), fontsize=12, color="#c00000", arrowprops=dict(arrowstyle="->", color="#c00000"))
  ax.text(-470, -80, "40 deg back:\nclear (away from\nthe bench)", fontsize=12, color="#2a7a2a")
  ax.text(330, -120, "80 deg forward:\ninto the vise\nand the bench", fontsize=12, color="#2a7a2a")
  ax.text(-20, -520, "hangs here at the start", ha="center", fontsize=11, color="#2a7a2a")
  ax.set_title("Leg D + hip in the vise by H8's post, seen from the OUTBOARD side (front to the RIGHT).\n"
               "The post is at the hip's front, so the vise and bench end up in front of the leg: "
               "yaw and roll are fine,\nbut the pitch test's 80 deg forward swing (49 cm leg) runs into them. "
               "Vise and bench drawn at a typical size.", fontsize=12)
  ax.set_xlim(-560, 640)
  ax.set_ylim(-600, 230)
  ax.set_aspect("equal")
  ax.axis("off")
  fig.savefig(OUT, dpi=110, bbox_inches="tight")
  print(OUT)


if __name__ == "__main__":
  main()
