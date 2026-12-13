"""The whole L2 leg D in one picture (2026-11-30, the builder: "we seem to be missing the complete picture"):
hip motor, thigh, knee, push-rod shin with both calf motors, cranks and rods, the ankle knuckle and the foot
with its swivel yokes (ankle.py). Everything is designed now; `designed=False` would draw a part see-through.

Frame for building: the knee's frame F (knee_test.py); drawn in the leg frame (x forward, y outboard, z up).
"""

from __future__ import annotations


import cadquery as cq
import numpy as np

from humanoid_cad.features import ORIGIN, Z
from humanoid_cad.leg import calf as C
from humanoid_cad.leg import knee_test as kt
from humanoid_cad.leg import thigh

SHIN, THIGH = C.SHIN, thigh.THIGH
GREY = "#7a7a7a"


def _about(shape: cq.Shape, centre: cq.Vector, deg: float) -> cq.Shape:
  return shape.rotate(centre, centre + Z, -deg) if deg else shape


def _colour(name: str, body: str) -> str:
  if "motor" in name:
    return GREY
  if "xt30" in name:
    return "#444444"
  if "608" in name or "axle" in name:
    return "#b5b5b5"
  if name == "pad":
    return "#333333"
  return {"shin": "tab:green", "knuckle": "tab:purple", "foot": "#9467bd", "yoke outboard": "tab:pink", "yoke inboard": "tab:pink",
          "crank HI": "tab:red", "crank LO": "tab:red"}.get(body, "tab:orange")  # rods + rod ends orange


def leg(knee: float = 0.0, ankle_pitch: float = 0.0, hip: float = 0.0, ankle_roll: float = 0.0) -> dict[str, tuple[cq.Shape, str, bool]]:
  """name -> (shape in F with the thigh vertical, colour, designed?). Angles in degrees (+ = bend; ankle + = toe down)."""
  from humanoid_cad.leg import ankle

  out: dict[str, tuple[cq.Shape, str, bool]] = {}
  up = cq.Vector(0, THIGH, 0)  # knee frame: the thigh hangs from the hip at y = +THIGH
  for n, s in thigh.LINK.moving().items():
    out[n] = (s.translate(up), "tab:blue", True)
  out["knee motor"] = (thigh.KNEE.motor(), GREY, True)
  out["hip motor"] = (kt.motor_f().translate(up), GREY, True)
  for n, (s, b) in ankle.scene(ankle_pitch, ankle_roll).items():  # shin, calf, ankle, foot (everything turns with the knee)
    out[n] = (_about(s, ORIGIN, knee), _colour(n, b), True)
  if hip:
    out = {n: (_about(s, up, hip), c, ok) for n, (s, c, ok) in out.items()}
  return out


def render(out_png) -> None:
  import matplotlib

  matplotlib.use("Agg")
  import matplotlib.pyplot as plt

  from humanoid_cad import preview

  rgb = lambda c: np.array(matplotlib.colors.to_rgb(c))  # noqa: E731
  poses = (("standing, seen from the outside", 0, 0, 0, 5, -90), ("standing, 3/4 view from behind", 0, 0, 0, 18, -130),
           ("bent-knee stance, foot flat (hip -25, knee 50, ankle -25)", 50, -25, -25, 5, -90))
  fig = plt.figure(figsize=(17, 8.5))
  fig.suptitle("Leg D, the whole leg (left), all designed: thigh blue, shin green, motors grey, cranks red, rods orange, "
               "ankle knuckle purple, foot violet, swivel yokes pink", fontsize=10)
  for k, (title, knee, ankle, hip, elev, azim) in enumerate(poses):
    ax = fig.add_subplot(1, 3, k + 1, projection="3d")
    for n, (s, c, designed) in leg(knee, ankle, hip).items():
      preview._draw(ax, preview.mesh(kt.to_world(s), 0.6), rgb(c), alpha=(0.95 if designed else 0.22), elev=elev, azim=azim)
    preview._equal(ax, np.array([-170.0, -80.0, -300.0]), np.array([110.0, 110.0, 250.0]))
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
  fig.tight_layout()
  fig.savefig(out_png, dpi=95)
  plt.close(fig)
