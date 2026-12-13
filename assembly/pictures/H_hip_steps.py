"""Leg D hip assembly, step by step (HIP_ASSEMBLY.md): each panel adds the step's parts in colour, the parts already
on in light grey. Run from the repo root: ./cad/run python assembly/pictures/H_hip_steps.py"""
import pathlib
import textwrap

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from humanoid_cad.leg import hip as H

OUT = pathlib.Path(__file__).with_suffix(".png")
DONE = "#dcdcdc"
FRONT, BACK, BELOW = (16, 35), (16, -145), (-25, 30)

STEPS = [  # (title, new part keys (prefixes), view)
  ("1. Yaw motor into H8: output down, plug pointing outboard. 6 x M3x12 + washers from below. H12 onto H8's post "
   "from the front: 2 x M4x16 set screws from below.", ["H8", "yaw motor", "yaw M3", "yaw xt30", "H12"], FRONT),
  ("2. Clamp H12's far end in the vise. H9 (6808 in) down over H5's journal; H5 up onto the yaw output: 6 x M4x16 + "
   "washers from below (long key).",
   ["H9", "6808", "H5"], BELOW),
  ("3. H9's 3 columns up into H8 (3 x M4x16 from below). The two H10 blocks under H9 (2 x M4x16 each from below).",
   ["H10+", "H10-"], BELOW),
  ("4. Roll motor into H6 (plug up), H3 on its output (6 x M4x16, NO washers). H6 up under H5's back: 4 x M4x16 DOWN "
   "through H5's back lugs.", ["H6", "roll motor", "roll M3", "roll xt30", "H3"], BACK),
  ("5. H7 up under H5's front (2 x M4x16 from below). H4 (608 in) behind H7's plate: roll shoulder bolt from the front, "
   "nylock behind (10 mm wrench from below).", ["H7", "H4", "roll axle"], BELOW),
  ("6. M02 into H1 (plug FORWARD, 4 x M3x12 + washers). H1 onto H3 + H4 (3 x M4x16), H11 on H1's front ear (2 x M4x16).",
   ["H1", "pitch motor", "pitch M3", "pitch xt30", "H11"], FRONT),
  ("7. The leg (T2 out) onto M02's output: T1, 6 x M4x16 + washers, bar hanging straight down. Hold the leg up "
   "from below while you do it.", ["thigh outer"], FRONT),
  ("8. T2 back in (3 lap screws loose). H2 on with T2's bar between H2's stops: shoulder bolt through H2 into T2's 608, "
   "5 x M4x16 into H3/H4/H11, nylock. Tighten the lap screws.", ["thigh inner", "H2", "pitch axle"], BACK),
]


def main() -> None:
  import cadquery as cq

  base = H._visible(H.posed())
  cut = cq.Solid.makeBox(400, 400, 400, cq.Vector(-200, -200, -95))  # the thigh's top only
  base = {k: (s.intersect(cut) if k.startswith("thigh") else s) for k, s in base.items()}
  fig = plt.figure(figsize=(24, 17))
  fig.suptitle("Leg D hip: assembly steps (HIP_ASSEMBLY.md). Colour = this step's parts; light grey = already on. "
               "In the vise by H12's arm from step 2.", fontsize=16)
  done: set[str] = set()
  orig = H._colour
  for i, (title, new, (el, az)) in enumerate(STEPS):
    now = {k for k in base if any(k == p or k.startswith(p + " ") for p in new)}  # "H1" must not catch H10-H12
    shown = {k: s for k, s in base.items() if k in done | now}
    if "H12" in shown and "H12" not in now:  # after step 1 only H12's cap: the arm would shrink the hip
      shown["H12"] = shown["H12"].intersect(cq.Solid.makeBox(400, 400, 400, cq.Vector(-200, -60, -200)))
    H._colour = lambda k, now=now: orig(k) if k in now else DONE
    r, c = divmod(i, 4)
    ax = fig.add_axes((0.25 * c, 0.49 - 0.47 * r, 0.25, 0.33), projection="3d")
    lo, hi = H._bounds(shown)
    H._draw(ax, shown, el, az, lo, hi)
    ax.set_box_aspect(tuple(hi - lo), zoom=1.3)
    view = {FRONT: "seen from the front, outboard", BACK: "seen from behind, inboard", BELOW: "seen from below, front"}[(el, az)]
    fig.text(0.25 * c + 0.125, 0.935 - 0.47 * r, textwrap.fill(title, 44) + f"\n({view})", fontsize=13, ha="center",
             va="top")
    done |= now
  H._colour = orig
  fig.savefig(OUT, dpi=72)
  print(OUT)


if __name__ == "__main__":
  main()
