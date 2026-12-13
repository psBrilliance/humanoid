"""Leg D + hip clamped by H12 (the vise arm): the vise grips the arm's far end on the INBOARD side, so the vise and
bench are beside the leg, not in front of it. Front view (roll swings) + top view (pitch swings). Hip/arm/leg numbers
from the CAD (hip.py, overview.whole_leg: reach 491 mm from the pitch axis, 525 from the roll axis); the vise and
bench are drawn at a typical size. Run: python3 assembly/pictures/hip_vise_arm.py"""
import math
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Rectangle, Wedge

OUT = pathlib.Path(__file__).with_suffix(".png")
ROLL_Z, REACH_R, REACH_P = 40.0, 525.0, 491.0
GRIP = (-170.0, -110.0)  # where the jaws grip the arm (y)
JAW_IN = -260.0  # the jaws run on inboard past the arm's end (a typical 150 mm jaw)
BENCH_EDGE = -120.0
LEG = "#2ca02c"


def leg_front(ax, q: float, **kw) -> None:
  """Leg seen from the front (y right = outboard), rolled q deg (+ = foot outward) about the roll axis."""
  c, s = math.cos(math.radians(q)), math.sin(math.radians(q))

  def tf(y, z):
    dy, dz = y, z - ROLL_Z
    return (dy * c - dz * s, ROLL_Z + dy * s + dz * c)

  blocks = [[(-30, 50), (40, 50), (40, -46), (-30, -46)],  # roll link + pitch motor
            [(-25, -46), (25, -46), (25, -170), (-25, -170)],  # thigh
            [(-25, -170), (62, -170), (62, -250), (-25, -250)],  # knee + its motor
            [(-22, -250), (22, -250), (22, -450), (-22, -450)],  # shin
            [(-40, -455), (45, -455), (45, -483), (-40, -483)]]  # foot
  for b in blocks:
    ax.add_patch(Polygon([tf(*p) for p in b], closed=True, **kw))


def main() -> None:
  fig, (a1, a2) = plt.subplots(1, 2, figsize=(20, 10.5), gridspec_kw=dict(width_ratios=(1.15, 1.0)))

  # ---- front view: y right (outboard), z up --------------------------------------------------------------------------
  a1.add_patch(Wedge((0, ROLL_Z), REACH_R + 15, -90 - 25, -90 + 30, fc="#e8f4e8", ec="none"))
  for q, a in ((-25, 0.35), (30, 0.35)):
    leg_front(a1, q, fc=LEG, alpha=a, ec="none")
  leg_front(a1, 0, fc=LEG, ec="none")
  a1.add_patch(Rectangle((-47, 67), 94, 36, fc="#1f77b4"))  # yaw link + H9
  a1.add_patch(Rectangle((-57, 102.5), 114, 48, fc="#6a51a3"))  # H8 + yaw motor
  a1.add_patch(Rectangle((-26.3, 90.3), 52.6, 66.4, fc="#9e9ac8", ec="#333333", lw=0.8))  # H12 cap
  a1.add_patch(Rectangle((-170, 125), 143.7, 31.7, fc="#bcbddc", ec="#333333", lw=0.8))  # H12 arm
  a1.text(-68, 141, "H12 arm", ha="center", va="center", fontsize=10)
  a1.add_patch(Rectangle((JAW_IN, 128), GRIP[1] - JAW_IN, 32, fc="#555555", alpha=0.9))
  a1.text((JAW_IN + GRIP[1]) / 2, 168, "vise jaws (front jaw shown)\ngrip the arm's last 60 mm", ha="center", fontsize=10)
  a1.add_patch(Rectangle((JAW_IN + 10, 5), BENCH_EDGE - JAW_IN - 10, 123, fc="#bbbbbb"))
  a1.text((JAW_IN + BENCH_EDGE) / 2 + 5, 60, "vise\nbody", ha="center", va="center", fontsize=11)
  a1.add_patch(Rectangle((-700, -35), 700 + BENCH_EDGE, 40, fc="#8b5a2b"))
  a1.text(-450, -15, "bench top", color="white", ha="center", va="center", fontsize=11)
  a1.plot([BENCH_EDGE, BENCH_EDGE], [-35, -560], color="#8b5a2b", ls="--", lw=1)
  a1.text(BENCH_EDGE - 14, -540, "bench edge", color="#8b5a2b", rotation=90, fontsize=10)
  a1.text(-700, -330, "rolled fully inward (25 deg)\nthe foot goes ~22 cm in\nUNDER the bench:\nkeep that clear", fontsize=11.5,
          color="#2a7a2a")
  a1.text(250, -250, "rolled outward (30 deg):\naway from the bench", fontsize=11.5, color="#2a7a2a")
  a1.set_title("From the FRONT (outboard to the right). Roll swings the leg sideways.", fontsize=13)
  a1.set_xlim(-720, 470)
  a1.set_ylim(-600, 230)
  a1.set_aspect("equal")
  a1.axis("off")

  # ---- top view, as seen standing in front of the bench looking down: bench at the top, you at the bottom. Leg D is a
  # LEFT leg: outboard (its left) faces you, so its front points to YOUR LEFT. A point (y outboard, x front) is drawn at
  # (-x, -y). (Before 2026-12-12 this view was drawn mirrored, front up with outboard right: that's a view from below.)
  def rect(y0, y1, x0, x1, **kw):
    a2.add_patch(Rectangle((-x1, -y1), x1 - x0, y1 - y0, **kw))

  back = REACH_P * math.sin(math.radians(40))
  fwd = REACH_P * math.sin(math.radians(80))
  rect(-30, 65, -back, fwd, fc="#e8f4e8", ec="none")
  a2.plot([-fwd, back], [-15, -15], color=LEG, lw=6, alpha=0.35)
  a2.annotate("", xy=(-fwd, -15), xytext=(-60, -15), arrowprops=dict(arrowstyle="->", color="#2a7a2a", lw=1.5))
  a2.annotate("", xy=(back, -15), xytext=(90, -15), arrowprops=dict(arrowstyle="->", color="#2a7a2a", lw=1.5))
  a2.text(-fwd, -110, f"pitch 80 deg FORWARD:\nthe foot reaches ~{fwd / 10:.0f} cm\nto your LEFT", fontsize=11.5,
          color="#2a7a2a")
  a2.text(back - 190, -110, f"pitch 40 deg back:\n~{back / 10:.0f} cm to your RIGHT", fontsize=11.5, color="#2a7a2a")
  a2.add_patch(Circle((0, 0), 46, fc="#6a51a3"))  # H8 ring + yaw motor
  rect(-39, 39, -85.5, -45.5, fc="#777777")  # roll motor (behind the hip)
  rect(-26.3, 26.3, 44, 92.3, fc="#9e9ac8", ec="#333333", lw=0.8)  # H12 cap
  rect(-170, -26.3, 44, 92.3, fc="#bcbddc", ec="#333333", lw=0.8)  # arm
  for x0, x1 in ((92.3, 115), (21, 44)):  # the two jaws, on the arm's front and back faces
    rect(JAW_IN, GRIP[1], x0, x1, fc="#555555")
  rect(-700, BENCH_EDGE, -500, 400, fc="#8b5a2b", alpha=0.25)
  a2.plot([-500, 400], [-BENCH_EDGE, -BENCH_EDGE], color="#8b5a2b", ls="--", lw=1)
  a2.text(-25, 330, "bench (and the vise on it)", ha="center", fontsize=12, color="#5a3a1b")
  a2.text(-68, 200, "jaws", ha="center", fontsize=10)
  a2.text(-10, -75, "hip", fontsize=11, ha="center")
  a2.text(-25, -330, "YOU, standing in front of the bench", ha="center", fontsize=12)
  a2.text(-470, 175, "the toe points\nto your LEFT", fontsize=11.5)
  a2.set_title("From ABOVE, as you see it from the front of the bench.\nPitch swings the leg along the bench edge.",
               fontsize=13)
  a2.set_xlim(-520, 420)
  a2.set_ylim(-380, 420)
  a2.set_aspect("equal")
  a2.axis("off")

  fig.suptitle("Leg D + hip clamped by H12: the vise grips the arm's INBOARD end, the hip hangs off the jaws' end past "
               "the bench edge.\nKeep clear, facing the bench: ~50 cm to your LEFT of the hip and ~32 cm to your RIGHT "
               "(pitch), and ~22 cm under the bench (roll inward). Vise and bench drawn at a typical size.", fontsize=14)
  fig.savefig(OUT, dpi=90, bbox_inches="tight")
  print(OUT)


if __name__ == "__main__":
  main()
