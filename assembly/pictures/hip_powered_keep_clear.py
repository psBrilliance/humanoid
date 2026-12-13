"""Where the foot goes in the powered hip runs (hip-feel), from above, as the builder has the rig (2026-12-12): facing the
leg, its toe toward them, so M02 (outboard) is on their RIGHT and H12's arm runs to their LEFT into the vise. Swings
from the CAD (hip_vise_arm.py: reach 491 mm from the pitch axis, 525 from the roll axis): pitch 80 forward / 40 back,
roll 30 out / 25 in, yaw ~35 each way about the hip. Run: python3 assembly/pictures/hip_powered_keep_clear.py"""
import math
import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

OUT = pathlib.Path(__file__).with_suffix(".png")
REACH_P, REACH_R, FOOT_W = 49.1, 52.5, 12.0  # cm
FWD, BACK = REACH_P * math.sin(math.radians(80)), REACH_P * math.sin(math.radians(40))
OUTW, INW = REACH_R * math.sin(math.radians(30)), REACH_R * math.sin(math.radians(25))


def main() -> None:
  fig, ax = plt.subplots(figsize=(11, 12))
  # x = your left (-) / right (+), y = away from you (+) / toward you (-); the hip at 0, 0
  ax.add_patch(Rectangle((-FOOT_W / 2, -FWD), FOOT_W, FWD + BACK, fc="#d62728", alpha=0.25, ec="#d62728", lw=2))
  ax.add_patch(Rectangle((-INW, -FOOT_W / 2), INW + OUTW, FOOT_W, fc="#1f77b4", alpha=0.25, ec="#1f77b4", lw=2))
  ax.add_patch(Circle((0, 0), 15, fc="#2ca02c", alpha=0.2, ec="#2ca02c", lw=2))
  ax.add_patch(Rectangle((-60, -3), 50, 6, fc="#7f7f7f", ec="black"))  # H12's arm, inboard, into the vise
  ax.add_patch(Rectangle((-75, -9), 16, 18, fc="#444444", ec="black"))  # the vise
  ax.add_patch(Circle((0, 0), 5, fc="black"))
  ax.add_patch(Rectangle((5, -4), 6, 8, fc="#555555", ec="black"))  # M02 on the outboard side
  kw = dict(fontsize=13, ha="center", va="center")
  ax.text(-40, -40, f"PITCH forward:\nthe foot comes ~{FWD:.0f} cm\nstraight toward the front\n(at you)", color="#d62728", **kw)
  ax.text(0, BACK + 5, f"PITCH back: ~{BACK:.0f} cm away, under the bench", color="#d62728", **kw)
  ax.text(OUTW + 13, 9, f"ROLL out:\n~{OUTW:.0f} cm to the\nM02 side", color="#1f77b4", **kw)
  ax.text(-INW - 2, 14, f"ROLL in: ~{INW:.0f} cm", color="#1f77b4", **kw)
  ax.text(20, -20, "YAW: the leg twists\n~35 deg each way", color="#2ca02c", fontsize=12, ha="left")
  ax.text(15, 6, "M02", fontsize=12, weight="bold")
  ax.text(-67, 13, "vise + H12's arm", fontsize=12, ha="center")
  ax.text(0, 6.5, "hip", fontsize=11, ha="center")
  # where to stand: front-right, outside the pitch strip and the roll's reach
  ax.add_patch(Circle((48, -40), 9, fc="#ffdd57", ec="black", lw=2))
  ax.text(48, -40, "STAND\nHERE", fontsize=12, weight="bold", **{k: v for k, v in kw.items() if k != "fontsize"})
  ax.add_patch(Circle((0, -75), 9, fc="none", ec="#d62728", lw=2, ls="--"))
  ax.text(0, -75, "not\nhere", fontsize=12, color="#d62728", ha="center", va="center")
  ax.text(48, -52, "beside the leg, not in front:\nhand on the power switch,\nwatch the first move", fontsize=11,
          ha="center", va="top")
  ax.set_xlim(-90, 75)
  ax.set_ylim(-90, 45)
  ax.set_aspect("equal")
  ax.grid(alpha=0.3)
  ax.set_xlabel("cm: your LEFT  <->  your RIGHT", fontsize=12)
  ax.set_ylabel("cm: toward YOU (front)  <->  away (back, under the bench)", fontsize=12)
  ax.set_title("Powered hip runs (hip-feel), seen from ABOVE as you stand facing the leg (the toe toward you).\n"
               "The foot's reach at each joint's stops: keep everything (and yourself) out of the coloured zones.",
               fontsize=13)
  fig.tight_layout()
  fig.savefig(OUT, dpi=80)
  print(OUT)


if __name__ == "__main__":
  main()
